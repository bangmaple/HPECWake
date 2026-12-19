#include "HPECWake.hpp"
#include <IOKit/IOLib.h>
#include <IOKit/pwr_mgt/RootDomain.h>
#include <IOKit/acpi/IOACPITypes.h>
#include <libkern/libkern.h>
#include <kern/clock.h>
#include <sys/sysctl.h>
#include <pexpert/pexpert.h>

#define super IOService
OSDefineMetaClassAndStructors(HPECWake, IOService)

#define HPECWAKE_VERSION "1.1.1"

static HPECWake *gSelf = nullptr;

static uint64_t rdmsr64safe(uint32_t msr)
{
    uint32_t lo, hi;
    __asm__ volatile("rdmsr" : "=a"(lo), "=d"(hi) : "c"(msr));
    return ((uint64_t)hi << 32) | lo;
}

static uint64_t uptimeMs()
{
    uint64_t abs = 0, ns = 0;
    clock_get_uptime(&abs);
    absolutetime_to_nanoseconds(abs, &ns);
    return ns / 1000000ULL;
}

/* debug.hpecwake.replay: read = replays done; write 1 = ECRI tail (ITLB, SBTN, PRIT), 2 = \_SB.PC00.TM06 only
 * (PT04 -> GSWS SW-SMI, no RAPL write), 3 = EC0._Q06 (what an AC replug runs). Root only. */
static int hpecwakeReplaySysctl(struct sysctl_oid *oidp, void *, int, struct sysctl_req *req)
{
    HPECWake *self = gSelf;
    int v = self ? (int)self->replayCount() : -1;
    int err = sysctl_handle_int(oidp, &v, 0, req);
    if (err || req->newptr == USER_ADDR_NULL)
        return err;
    if (!self || v < 1 || v > 3)
        return EINVAL;
    return self->requestReplay(v) < 0 ? EIO : 0;
}

static int hpecwakeStatusSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req)
{
    char b[400];
    HPECWake *self = gSelf;
    snprintf(b, sizeof(b), "v" HPECWAKE_VERSION " replays=%u last: %s", self ? self->replayCount() : 0,
             self ? self->replayText() : "(not started)");
    return SYSCTL_OUT(req, b, strlen(b) + 1);
}

SYSCTL_NODE(_debug, OID_AUTO, hpecwake, CTLFLAG_RW | CTLFLAG_LOCKED, 0, "HPECWake: EC wake filter + ECRI boot replay");
SYSCTL_PROC(_debug_hpecwake, OID_AUTO, replay, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, nullptr, 0,
            hpecwakeReplaySysctl, "I", "write 1 = ECRI tail, 2 = TM06 (SW-SMI only), 3 = _Q06; read = count");
SYSCTL_PROC(_debug_hpecwake, OID_AUTO, status, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, nullptr, 0,
            hpecwakeStatusSysctl, "A", "last replay result");

IOACPIPlatformDevice *HPECWake::findEc()
{
    if (fEc) return fEc;
    /* EC0 is ECWK's sibling under \_SB.PC00.LPCB */
    IORegistryEntry *parent = fAcpi ? fAcpi->getParentEntry(gIOACPIPlane) : nullptr;
    OSIterator *it = parent ? parent->getChildIterator(gIOACPIPlane) : nullptr;
    if (!it) return nullptr;
    while (OSObject *o = it->getNextObject()) {
        IORegistryEntry *e = OSDynamicCast(IORegistryEntry, o);
        const char *n = e ? e->getName(gIOACPIPlane) : nullptr;
        if (n && (!strcmp(n, "EC0") || !strcmp(n, "EC0_"))) {
            if (auto *d = OSDynamicCast(IOACPIPlatformDevice, e)) { d->retain(); fEc = d; break; }
        }
    }
    it->release();
    return fEc;
}

/* Returns 0 done, 1 = EC multi-byte reads not working yet (retry), -1 = error. Work loop gate held. */
int HPECWake::runReplay(int mode)
{
    IOACPIPlatformDevice *ec = findEc();
    uint64_t t = uptimeMs();
    if (!ec) {
        snprintf(fReplayTxt, sizeof(fReplayTxt), "mode %d at %llu ms: EC0 not found", mode, t);
        setProperty("LastReplay", fReplayTxt);
        return -1;
    }
    uint64_t lr0 = rdmsr64safe(0x64F);
    IOReturn r1 = kIOReturnSuccess, r2 = kIOReturnSuccess, r3 = kIOReturnSuccess, r4 = kIOReturnSuccess;
    UInt32 bap = 0;
    const char *what = "?";
    int ret = 0;
    if (mode == 1) {
        what = "ECRI tail ITLB/GBAP/SBTN/PRIT";
        r1 = ec->evaluateObject("ITLB");
        if (r1 != kIOReturnSuccess) {
            ret = 1;
        } else {
            r2 = ec->evaluateInteger("GBAP", &bap);
            if (r2 == kIOReturnSuccess) {
                OSNumber *a = OSNumber::withNumber((unsigned long long)bap, 32);
                OSNumber *b = OSNumber::withNumber(0x81ULL, 32);
                OSObject *pr[2] = { a, b };
                r3 = (a && b) ? ec->evaluateObject("SBTN", nullptr, pr, 2) : kIOReturnNoMemory;
                OSSafeReleaseNULL(a);
                OSSafeReleaseNULL(b);
            }
            r4 = ec->evaluateObject("PRIT");
            if (r4 != kIOReturnSuccess) ret = -1;
        }
    } else if (mode == 2) {
        what = "PC00.TM06 (PT04 -> GSWS)";
        IORegistryEntry *lpcb = ec->getParentEntry(gIOACPIPlane);
        IOACPIPlatformDevice *pc00 = lpcb ? OSDynamicCast(IOACPIPlatformDevice, lpcb->getParentEntry(gIOACPIPlane)) : nullptr;
        const char *pn = pc00 ? pc00->getName(gIOACPIPlane) : nullptr;
        if (pc00 && pn && !strncmp(pn, "PC00", 4)) r1 = pc00->evaluateObject("TM06");
        else r1 = kIOReturnNotFound;
        if (r1 != kIOReturnSuccess) ret = -1;
    } else {
        what = "EC0._Q06";
        r1 = ec->evaluateObject("_Q06");
        if (r1 != kIOReturnSuccess) ret = -1;
    }
    uint64_t lr1 = rdmsr64safe(0x64F);
    if (ret != 1) fReplays++;
    snprintf(fReplayTxt, sizeof(fReplayTxt),
             "#%u mode %d %s at %llu ms (%llu ms): r 0x%x 0x%x(bap %u) 0x%x 0x%x; 64F 0x%llx -> 0x%llx%s",
             fReplays, mode, what, t, uptimeMs() - t, (unsigned)r1, (unsigned)r2, (unsigned)bap, (unsigned)r3,
             (unsigned)r4, lr0, lr1, ret == 1 ? " (EC not ready, retry)" : "");
    setProperty("LastReplay", fReplayTxt);
    setProperty("Replays", (unsigned long long)fReplays, 32);
    IOLog("HPECWake: replay %s\n", fReplayTxt);
    return ret;
}

IOReturn HPECWake::replayAction(OSObject *owner, void *mode, void *res, void *, void *)
{
    HPECWake *self = OSDynamicCast(HPECWake, owner);
    int r = self ? self->runReplay((int)(uintptr_t)mode) : -1;
    if (res) *(int *)res = r;
    return kIOReturnSuccess;
}

int HPECWake::requestReplay(int mode)
{
    int r = -1;
    if (!fWL) return -1;
    fWL->runAction(&HPECWake::replayAction, this, (void *)(uintptr_t)mode, &r);
    return r;
}

void HPECWake::bootTimerFired(OSObject *owner, IOTimerEventSource *)
{
    HPECWake *self = OSDynamicCast(HPECWake, owner);
    if (!self) return;
    self->fBootTries++;
    if (self->runReplay(1) == 1 && self->fBootTries < 15 && self->fBootTimer)
        self->fBootTimer->setTimeoutMS(2000);
}

void HPECWake::findLid()
{
    if (fLid) return;
    IORegistryIterator *it = IORegistryIterator::iterateOver(gIOACPIPlane, kIORegistryIterateRecursively);
    if (!it) return;
    while (OSObject *o = it->getNextObject()) {
        IORegistryEntry *e = OSDynamicCast(IORegistryEntry, o);
        const char *n = e ? e->getName(gIOACPIPlane) : nullptr;
        if (n && (!strcmp(n, "LID") || !strcmp(n, "LID_"))) {
            if (auto *d = OSDynamicCast(IOACPIPlatformDevice, e)) { d->retain(); fLid = d; break; }
        }
    }
    it->release();
}

bool HPECWake::start(IOService *provider)
{
    if (!super::start(provider)) return false;
    fAcpi = OSDynamicCast(IOACPIPlatformDevice, provider);
    IOReturn wc = fAcpi ? fAcpi->setSystemWakeCapabilityEnable(true) : kIOReturnUnsupported;
    findLid();
    fWL = IOWorkLoop::workLoop();
    if (fWL) {
        fTimer = IOTimerEventSource::timerEventSource(this, &HPECWake::timerFired);
        if (fTimer && fWL->addEventSource(fTimer) != kIOReturnSuccess) OSSafeReleaseNULL(fTimer);
        fBootTimer = IOTimerEventSource::timerEventSource(this, &HPECWake::bootTimerFired);
        if (fBootTimer && fWL->addEventSource(fBootTimer) != kIOReturnSuccess) OSSafeReleaseNULL(fBootTimer);
    }
    int delay = 6;
    if (PE_parse_boot_argn("hpecwake_replay", &delay, sizeof(delay))) {
        if (delay < 0) delay = 0;
        if (delay > 600) delay = 600;
    }
    if (fBootTimer && delay > 0) fBootTimer->setTimeoutMS((uint32_t)delay * 1000U);
    setProperty("BootReplayDelay", (unsigned long long)delay, 32);
    setProperty("LastReplay", fReplayTxt);
    gSelf = this;
    sysctl_register_oid(&sysctl__debug_hpecwake);
    sysctl_register_oid(&sysctl__debug_hpecwake_replay);
    sysctl_register_oid(&sysctl__debug_hpecwake_status);
    setProperty("IOPlatformSleepAction", (unsigned long long)kActionPriority, 32);
    setProperty("IOPlatformQuiesceAction", (unsigned long long)kActionPriority, 32);
    setProperty("IOPlatformWakeAction", (unsigned long long)kWakePriority, 32);
    setProperty("IOPlatformActiveAction", (unsigned long long)kWakePriority, 32);
    setProperty("Version", HPECWAKE_VERSION);
    setProperty("LidFound", fLid != nullptr);
    snprintf(fBuf, sizeof(fBuf), "0x%x", (unsigned)wc);
    setProperty("WakeCapabilitySet", fBuf);
    publish();
    registerService();
    IOLog("HPECWake: " HPECWAKE_VERSION " started (wakeCap 0x%x, lid %d, boot replay in %d s)\n", (unsigned)wc, fLid != nullptr, delay);
    return true;
}

void HPECWake::stop(IOService *provider)
{
    if (gSelf == this) {
        sysctl_unregister_oid(&sysctl__debug_hpecwake_status);
        sysctl_unregister_oid(&sysctl__debug_hpecwake_replay);
        sysctl_unregister_oid(&sysctl__debug_hpecwake);
        gSelf = nullptr;
    }
    if (fWL && fBootTimer) { fBootTimer->cancelTimeout(); fWL->removeEventSource(fBootTimer); }
    if (fWL && fTimer) { fTimer->cancelTimeout(); fWL->removeEventSource(fTimer); }
    super::stop(provider);
}

void HPECWake::free()
{
    OSSafeReleaseNULL(fTimer);
    OSSafeReleaseNULL(fBootTimer);
    OSSafeReleaseNULL(fEc);
    OSSafeReleaseNULL(fWL);
    OSSafeReleaseNULL(fLid);
    super::free();
}

/* ACPI EC query protocol on the raw ports; only used while ACPI is quiesced (sleep/wake actions). */
void HPECWake::drain(uint32_t ibfWaitUs, uint8_t *buf, uint32_t *count, bool *timedOut)
{
    const uint32_t steps = ibfWaitUs / 10U ? ibfWaitUs / 10U : 1U;
    for (uint32_t iter = 0; iter < kMaxQ; iter++) {
        uint8_t sc = inb(kEcCmdPort);
        if (sc == 0xFF || (sc & (kEcObf | kEcSciEvt)) == 0) break;
        if (sc & kEcObf) { (void)inb(kEcDataPort); IODelay(50); continue; }
        uint32_t w = 0;
        while ((inb(kEcCmdPort) & kEcIbf) && w < steps) { IODelay(10); w++; }
        if (w >= steps) { *timedOut = true; break; }
        outb(kEcCmdPort, kEcCmdQuery);
        w = 0;
        while (!(inb(kEcCmdPort) & kEcObf) && w < steps) { IODelay(10); w++; }
        if (w >= steps) { *timedOut = true; break; }
        uint8_t q = inb(kEcDataPort);
        if (q && *count < kMaxQ) buf[(*count)++] = q;
        IODelay(200);
    }
}

void HPECWake::onSleep()
{
    uint32_t type = 0;
    if (IOPMrootDomain *pm = getPMRootDomain()) {
        OSNumber *n = OSDynamicCast(OSNumber, pm->copyProperty("IOPMSystemSleepType"));
        if (n) type = n->unsigned32BitValue();
        OSSafeReleaseNULL(n);
    }
    fArmed = (type == 7U);   /* S0ix / deep idle */
    if (!fArmed) return;
    fPreN = 0; fPreTimedOut = false;
    drain(5000U, fPreQ, &fPreN, &fPreTimedOut);
    /* a query that is still on its way (charger/battery after the display went off) gets 300 ms */
    for (uint32_t ms = 0, quiet = 0; ms < 300U && quiet < 4U; ms += 25U) {
        IOSleep(25);
        uint8_t sc = inb(kEcCmdPort);
        if (sc != 0xFF && (sc & (kEcObf | kEcSciEvt))) { drain(5000U, fPreQ, &fPreN, &fPreTimedOut); quiet = 0; }
        else quiet++;
    }
    clearGpe();
}

void HPECWake::onQuiesce()
{
    /* interrupts off: no sleeping, logging or allocation */
    if (!fArmed) return;
    drain(2000U, fPreQ, &fPreN, &fPreTimedOut);
    clearGpe();
}

void HPECWake::onActive()
{
    if (!fArmed) return;
    fWakeSts = inb(kGpe0Sts6ePort);
    fWakeEn = inb(kGpe0En6ePort);
}

void HPECWake::onWake()
{
    if (!fArmed) return;
    fArmed = false;
    fCycles++;
    fGpeFired = (fWakeSts & kGpe6eMask) != 0;
    fWakeN = 0; fWakeTimedOut = false; fPromoted = false; fLidOpen = -1; fChecks = 0;
    fReason = fGpeFired ? "(pending)" : "(not EC)";
    if (fGpeFired) {
        drain(25000U, fWakeQ, &fWakeN, &fWakeTimedOut);
        clearGpe();
    }
    /* ACPI is back once the platform wake actions are done: decide from a timer */
    if (fTimer) fTimer->setTimeoutMS(80);
}

void HPECWake::timerFired(OSObject *owner, IOTimerEventSource *)
{
    HPECWake *self = OSDynamicCast(HPECWake, owner);
    if (!self) return;
    if (!self->fGpeFired) { self->publish(); return; }
    self->findLid();
    UInt32 lid = 1;
    bool lidOk = self->fLid && self->fLid->evaluateInteger("_LID", &lid) == kIOReturnSuccess;
    self->fLidOpen = lidOk ? (lid != 0) : -1;
    bool power = false;
    for (uint32_t i = 0; i < self->fWakeN; i++)
        if (self->fWakeQ[i] == kQPower) power = true;
    /* AppleACPIButtons re-reads _LID on this notify, so macOS's clamshell state follows the hardware */
    if (self->fLid)
        self->fLid->messageClients(kIOACPIMessageDeviceNotification, (void *)(uintptr_t)0x80);
    if (power || self->fLidOpen == 1) {
        self->fPromoted = true;
        self->fPromotions++;
        self->fReason = power ? "PowerButton" : "LidOpen";
        if (IOPMrootDomain *pm = getPMRootDomain())
            pm->requestUserActive(self, self->fReason);
    } else if (++self->fChecks < 3) {
        /* the lid switch can lag the EC event: look twice more, 150 ms apart */
        if (self->fTimer) self->fTimer->setTimeoutMS(150);
        return;
    } else {
        self->fDarkStays++;
        self->fReason = "LidClosed: stay dark";
    }
    self->publish();
}

static void hex(const uint8_t *b, uint32_t n, char *d, size_t sz)
{
    size_t p = 0;
    d[0] = 0;
    if (!n) { snprintf(d, sz, "(none)"); return; }
    for (uint32_t i = 0; i < n && p + 6 < sz; i++)
        p += (size_t)snprintf(d + p, sz - p, "%s0x%02x", i ? " " : "", b[i]);
}

void HPECWake::publish()
{
    setProperty("Cycles", (unsigned long long)fCycles, 32);
    setProperty("Promotions", (unsigned long long)fPromotions, 32);
    setProperty("DarkStays", (unsigned long long)fDarkStays, 32);
    setProperty("LastGpe6eFired", fGpeFired);
    setProperty("LastLidOpen", (unsigned long long)(uint32_t)fLidOpen, 32);
    setProperty("LastReason", fReason);
    setProperty("LastPreTimedOut", fPreTimedOut);
    setProperty("LastWakeTimedOut", fWakeTimedOut);
    hex(fPreQ, fPreN, fBuf, sizeof(fBuf)); setProperty("LastPreSleepQueries", fBuf);
    hex(fWakeQ, fWakeN, fBuf, sizeof(fBuf)); setProperty("LastWakeQueries", fBuf);
    snprintf(fBuf, sizeof(fBuf), "sts 0x%02x en 0x%02x", fWakeSts, fWakeEn); setProperty("LastWakeGpe", fBuf);
}

IOReturn HPECWake::callPlatformFunction(const OSSymbol *f, bool w, void *p1, void *p2, void *p3, void *p4)
{
    if (f) {
        if (f->isEqualTo("IOPlatformSleepAction")) { onSleep(); return kIOReturnSuccess; }
        if (f->isEqualTo("IOPlatformQuiesceAction")) { onQuiesce(); return kIOReturnSuccess; }
        if (f->isEqualTo("IOPlatformActiveAction")) { onActive(); return kIOReturnSuccess; }
        if (f->isEqualTo("IOPlatformWakeAction")) { onWake(); return kIOReturnSuccess; }
    }
    return super::callPlatformFunction(f, w, p1, p2, p3, p4);
}
