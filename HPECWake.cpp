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

#define HPECWAKE_VERSION "1.2.4"

static HPECWake *gSelf = nullptr;
/* 1.2.4: power-button state provider (see HPECWake::powerButtonState) */
static const OSSymbol *gPbsSym = nullptr;
static volatile uint32_t gPbsQueries = 0, gPbsDown = 0, gPbsErrors = 0;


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

/* 1.2.2: "root N: leaf(Class)=busy ..." = services that are busy while none of their children is (the ones the
 * registry waits for). Registry walk only: no hardware access. */
uint32_t HPECWake::busyScan(char *out, size_t sz)
{
    IOService *root = IOService::getServiceRoot();
    const uint32_t rb = root ? root->getBusyState() : 0;
    size_t p = (size_t)snprintf(out, sz, "root %u", rb);
    if (!rb) return 0;
    IORegistryIterator *it = IORegistryIterator::iterateOver(gIOServicePlane, kIORegistryIterateRecursively);
    if (!it) return rb;
    uint32_t leaves = 0;
    while (IORegistryEntry *e = it->getNextObject()) {
        IOService *s = OSDynamicCast(IOService, e);
        if (!s || !s->getBusyState()) continue;
        bool childBusy = false;
        if (OSIterator *ci = s->getChildIterator(gIOServicePlane)) {
            while (OSObject *o = ci->getNextObject()) {
                IOService *c = OSDynamicCast(IOService, o);
                if (c && c->getBusyState()) { childBusy = true; break; }
            }
            ci->release();
        }
        if (childBusy) continue;
        leaves++;
        if (p + 64 < sz)
            p += (size_t)snprintf(out + p, sz - p, "%s %s(%s)=%u", leaves == 1 ? ":" : "", s->getName(),
                                  s->getMetaClass()->getClassName(), s->getBusyState());
    }
    if (!it->isValid() && p + 12 < sz) snprintf(out + p, sz - p, " (changed)");
    it->release();
    return rb;
}

/* debug.hpecwake.busy: live scan (read only) */
static int hpecwakeBusySysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req)
{
    const size_t sz = 1024;
    char *b = (char *)IOMalloc(sz);
    if (!b) return ENOMEM;
    HPECWake::busyScan(b, sz);
    int err = SYSCTL_OUT(req, b, strlen(b) + 1);
    IOFree(b, sz);
    return err;
}

/* 1.2.3d1, debug.hpecwake.buttons (read only, thread context): the values EC0._Q30 (power key press) tests, and its
 * breadcrumbs \EA14 (0x30000000 on entry, | 1 once PWPR ran) / \EA15 (_Q31, release). For the power key that does nothing. */
static int hpecwakeButtonsSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req)
{
    const size_t sz = 512;
    char *b = (char *)IOMalloc(sz);
    if (!b) return ENOMEM;
    if (gSelf) gSelf->buttonsScan(b, sz); else snprintf(b, sz, "not started");
    int err = SYSCTL_OUT(req, b, strlen(b) + 1);
    IOFree(b, sz);
    return err;
}

void HPECWake::buttonsScan(char *out, size_t sz)
{
    IOACPIPlatformDevice *ec = findEc();
    if (!ec) { snprintf(out, sz, "EC0 not found"); return; }
    /* single-segment names resolve upward from EC0 (ACPI scope search): EA14/EA15/PB1E/OSYS live in the root scope */
    struct Item { IOACPIPlatformDevice *dev; const char *label, *name; };
    const Item items[] = {
        { ec, "EA14", "EA14" }, { ec, "EA15", "EA15" }, { ec, "VBDS", "VBDS" }, { ec, "EC23", "EC23" },
        { ec, "PTEN", "PTEN" }, { ec, "ECRG", "ECRG" }, { ec, "G460", "G460" }, { ec, "PB1E", "PB1E" }, { ec, "OSYS", "OSYS" },
        { fNub[kNPwrb], "PWRB.UPPS", "UPPS" }, { fNub[kNPwrb], "PWRB.PBST", "PBST" }, { fNub[kNHidd], "HIDD.BTLD", "BTLD" },
    };
    size_t n = (size_t)snprintf(out, sz, "pbs queries %u down %u errors %u | ", gPbsQueries, gPbsDown, gPbsErrors);
    for (size_t i = 0; i < sizeof(items) / sizeof(items[0]) && n < sz; i++) {
        UInt32 v = 0;
        IOReturn r = items[i].dev ? items[i].dev->evaluateInteger(items[i].name, &v) : kIOReturnNotFound;
        int k = (r == kIOReturnSuccess) ? snprintf(out + n, sz - n, "%s%s=0x%x", i ? " " : "", items[i].label, (unsigned)v)
                                        : snprintf(out + n, sz - n, "%s%s=err0x%x", i ? " " : "", items[i].label, (unsigned)r);
        if (k < 0) break;
        n += (size_t)k;
    }
}

static int hpecwakeStatusSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req)
{
    const size_t bsz = 1600;
    char *b = (char *)IOMalloc(bsz);   /* 1.2.2: too big for the stack (-Wframe-larger-than=1024) */
    if (!b) return ENOMEM;
    HPECWake *self = gSelf;
    if (!self) {
        snprintf(b, bsz, "v" HPECWAKE_VERSION " (not started)");
    } else {
        snprintf(b, bsz, "v" HPECWAKE_VERSION " replays=%u last: %s | resleep %s minpct %d: cycles %u resleeps %u"
                 " last '%s'; notify totals BAT0 %d AC %d LID %d PWRB %d HIDD %d | qreplay %s %u last %s | sleepgate %s miss %u",
                 self->replayCount(), self->replayText(), self->fResleepOn ? "on" : "off", self->fMinPct,
                 self->cycles(), self->resleeps(), self->resleepWhy(), self->notifyTotal(0), self->notifyTotal(1),
                 self->notifyTotal(2), self->notifyTotal(3), self->notifyTotal(4), self->qReplayOn() ? "on" : "off",
                 self->qReplays(), self->qReplayText(), self->sleepGateOn() ? "on" : "off", self->sleepGateMiss());
        size_t p = strlen(b);
        for (int i = 0; i < 4 && p + 16 < bsz; i++, p = strlen(b))
            snprintf(b + p, bsz - p, " | darkwake busy #%d %s", i, self->busySnap(i)[0] ? self->busySnap(i) : "-");
        if (p + 80 < bsz) { char t[96]; self->btpStatus(t, sizeof(t)); snprintf(b + p, bsz - p, " | %s", t); }
    }
    int err = SYSCTL_OUT(req, b, strlen(b) + 1);
    IOFree(b, bsz);
    return err;
}

/* debug.hpecwake.resleep: 1 = battery-only EC wakes go back to sleep (default), 0 = off (log only). Root only. */
static int hpecwakeResleepSysctl(struct sysctl_oid *oidp, void *, int, struct sysctl_req *req)
{
    HPECWake *self = gSelf;
    int v = self ? (self->fResleepOn ? 1 : 0) : -1;
    int err = sysctl_handle_int(oidp, &v, 0, req);
    if (err || req->newptr == USER_ADDR_NULL)
        return err;
    if (!self || (v != 0 && v != 1))
        return EINVAL;
    self->fResleepOn = (v == 1);
    return 0;
}

SYSCTL_NODE(_debug, OID_AUTO, hpecwake, CTLFLAG_RW | CTLFLAG_LOCKED, 0, "HPECWake: EC wake filter + ECRI boot replay");
SYSCTL_PROC(_debug_hpecwake, OID_AUTO, replay, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, nullptr, 0,
            hpecwakeReplaySysctl, "I", "write 1 = ECRI tail, 2 = TM06 (SW-SMI only), 3 = _Q06; read = count");
SYSCTL_PROC(_debug_hpecwake, OID_AUTO, status, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, nullptr, 0,
            hpecwakeStatusSysctl, "A", "last replay result");
SYSCTL_PROC(_debug_hpecwake, OID_AUTO, buttons, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, nullptr, 0,
            hpecwakeButtonsSysctl, "A", "power key: _Q30 inputs and EA14/EA15 breadcrumbs");
SYSCTL_PROC(_debug_hpecwake, OID_AUTO, busy, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, nullptr, 0,
            hpecwakeBusySysctl, "A", "IOKit services busy right now (leaf view)");
SYSCTL_PROC(_debug_hpecwake, OID_AUTO, resleep, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, nullptr, 0,
            hpecwakeResleepSysctl, "I", "1 = battery-only EC wakes go back to sleep, 0 = off");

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
    self->attachNotifiers();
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

IOACPIPlatformDevice *HPECWake::findNamed(const char *name)
{
    IOACPIPlatformDevice *found = nullptr;
    IORegistryIterator *it = IORegistryIterator::iterateOver(gIOACPIPlane, kIORegistryIterateRecursively);
    if (!it) return nullptr;
    while (OSObject *o = it->getNextObject()) {
        IORegistryEntry *e = OSDynamicCast(IORegistryEntry, o);
        const char *n = e ? e->getName(gIOACPIPlane) : nullptr;
        if (n && !strcmp(n, name)) {
            if (auto *d = OSDynamicCast(IOACPIPlatformDevice, e)) { d->retain(); found = d; break; }
        }
    }
    it->release();
    return found;
}

/* ACPI Notify() reaches a device nub as messageClients(kIOACPIMessageDeviceNotification, value), which also goes to
 * general-interest notifiers. Runs on the ACPI notify thread: only atomics and plain stores here. */
IOReturn HPECWake::notifyHandler(void *target, void *ref, UInt32 type, IOService *, void *arg, vm_size_t)
{
    HPECWake *self = (HPECWake *)target;
    uint32_t i = (uint32_t)(uintptr_t)ref;
    if (!self || type != kIOACPIMessageDeviceNotification || i >= kNCount) return kIOReturnSuccess;
    if (i == kNLid && self->fSelfNotify) return kIOReturnSuccess;   /* our own _LID re-read nudge */
    self->fNotifyLast[i] = (UInt32)(uintptr_t)arg;
    if (i == kNBat0 && !(self->fNotifyMask & (1U << kNBat0))) self->fBatMs = uptimeMs();
    OSBitOrAtomic(1U << i, &self->fNotifyMask);
    OSIncrementAtomic(&self->fNotifyTotal[i]);
    return kIOReturnSuccess;
}

void HPECWake::attachNotifiers()
{
    static const char *const names[kNCount] = { "BAT0", "AC", "LID", "PWRB", "HIDD" };
    static const char *const alt[kNCount] = { "BAT0", "AC__", "LID_", "PWRB", "HIDD" };
    const OSSymbol *gen = gIOGeneralInterest;
    if (!gen) return;
    for (int i = 0; i < kNCount; i++) {
        if (fNotif[i]) continue;
        if (!fNub[i]) fNub[i] = findNamed(names[i]);
        if (!fNub[i]) fNub[i] = findNamed(alt[i]);
        if (!fNub[i]) continue;
        fNotif[i] = fNub[i]->registerInterest(gen, &HPECWake::notifyHandler, this, (void *)(uintptr_t)i);
    }
    char b[64];
    snprintf(b, sizeof(b), "BAT0 %d AC %d LID %d PWRB %d HIDD %d", fNotif[0] != nullptr, fNotif[1] != nullptr,
             fNotif[2] != nullptr, fNotif[3] != nullptr, fNotif[4] != nullptr);
    setProperty("NotifyListeners", b);
}

/* Fresh values from ACPI (not the battery driver's cache, which may be stale in a dark wake). */
bool HPECWake::batteryPercent(int *pct, int *acOnline, uint64_t *remOut, uint64_t *fullOut)
{
    *pct = -1; *acOnline = -1;
    UInt32 psr = 0;
    if (fNub[kNAc] && fNub[kNAc]->evaluateInteger("_PSR", &psr) == kIOReturnSuccess) *acOnline = psr ? 1 : 0;
    if (!fNub[kNBat0]) return false;
    OSObject *bst = nullptr, *bix = nullptr;
    uint64_t rem = 0, full = 0;
    bool ok = false;
    if (fNub[kNBat0]->evaluateObject("_BST", &bst) == kIOReturnSuccess) {
        OSArray *a = OSDynamicCast(OSArray, bst);
        OSNumber *n = a && a->getCount() >= 4 ? OSDynamicCast(OSNumber, a->getObject(2)) : nullptr;
        if (n) { rem = n->unsigned64BitValue(); ok = true; }
    }
    if (ok) {
        ok = false;
        uint32_t idx = 3;
        if (fNub[kNBat0]->evaluateObject("_BIX", &bix) != kIOReturnSuccess) {
            OSSafeReleaseNULL(bix);
            idx = 2;
            if (fNub[kNBat0]->evaluateObject("_BIF", &bix) != kIOReturnSuccess) OSSafeReleaseNULL(bix);
        }
        OSArray *a = OSDynamicCast(OSArray, bix);
        OSNumber *n = a && a->getCount() > idx ? OSDynamicCast(OSNumber, a->getObject(idx)) : nullptr;
        if (n) { full = n->unsigned64BitValue(); ok = true; }
    }
    OSSafeReleaseNULL(bst);
    OSSafeReleaseNULL(bix);
    if (!ok || !full || full >= 0xFFFFFFFFULL || rem >= 0xFFFFFFFFULL || rem > full + full / 10U) return false;
    *pct = (int)((rem * 100ULL) / full);
    if (remOut) *remOut = rem;
    if (fullOut) *fullOut = full;
    return true;
}

void HPECWake::logCycle()
{
    UInt32 m = fNotifyMask;
    char n[160];
    snprintf(n, sizeof(n), "BAT0 %s0x%02x AC %s0x%02x LID %s0x%02x PWRB %s0x%02x HIDD %s0x%02x",
             (m & 1U) ? "" : "-", fNotifyLast[0], (m & 2U) ? "" : "-", fNotifyLast[1], (m & 4U) ? "" : "-",
             fNotifyLast[2], (m & 8U) ? "" : "-", fNotifyLast[3], (m & 16U) ? "" : "-", fNotifyLast[4]);
    setProperty("LastWakeNotifies", n);
    snprintf(fBuf, sizeof(fBuf), "sts %d en %d", (fWakeSts23 & kGpe23Mask) != 0, (fWakeEn23 & kGpe23Mask) != 0);
    setProperty("LastWakeGpe23", fBuf);
    IOLog("HPECWake: ecwake #%u slept %llu s, +%llu ms: gpe6e %d gpe23 %s lid %d notify [%s] batt %d%% ac %d -> %s / %s\n",
          fCycles, (fWakeMs - fSleepMs) / 1000ULL, uptimeMs() - fWakeMs, fGpeFired, fBuf, fLidOpen, n, fPct, fAc,
          fReason, fResleepWhy);
}

void HPECWake::resleepPoll()
{
    const UInt32 other = (1U << kNAc) | (1U << kNLid) | (1U << kNPwrb) | (1U << kNHidd);
    uint64_t now = uptimeMs();
    UInt32 m = fNotifyMask;
    /* queries this driver drained itself at wake never reach ACPI: judge them by code (0x09 = battery status) */
    bool qBat = false, qOther = false;
    for (uint32_t i = 0; i < fWakeN; i++) {
        if (fWakeQ[i] == kQBattery) qBat = true;
        else qOther = true;
    }
    fPolls++;
    if (qBat && !(m & (1U << kNBat0))) {
        m |= 1U << kNBat0;
        fBatMs = now > 1500ULL ? now - 1500ULL : 0;
    }
    if ((m & other) || qOther) {
        fResleepWhy = "stay: AC/lid/power/hotkey event";
    } else if (!(m & (1U << kNBat0))) {
        if (now - fWakeMs < 10000ULL && fTimer) { fTimer->setTimeoutMS(500); return; }
        fResleepWhy = "stay: no BAT0 notify within 10 s";
    } else if (now - fBatMs < 1500ULL && fTimer) {
        fTimer->setTimeoutMS(500);   /* let the battery driver read the new state first */
        return;
    } else {
        UInt32 lid = 1;
        uint32_t caps = 0xFFFFFFFFU;
        IOPMrootDomain *pm = getPMRootDomain();
        if (pm) {
            OSNumber *c = OSDynamicCast(OSNumber, pm->copyProperty("System Capabilities"));
            if (c) caps = c->unsigned32BitValue();
            OSSafeReleaseNULL(c);
        }
        bool lidOk = fLid && fLid->evaluateInteger("_LID", &lid) == kIOReturnSuccess;
        bool batOk = batteryPercent(&fPct, &fAc);
        if (!lidOk || lid) fResleepWhy = "stay: lid open or unreadable";
        else if (!pm || caps == 0xFFFFFFFFU || (caps & kIOPMSystemCapabilityGraphics)) fResleepWhy = "stay: not a dark wake";
        else if (!batOk) fResleepWhy = "stay: battery unreadable";
        else if (fAc != 0) fResleepWhy = "stay: on AC or AC unknown";
        else if (fPct < fMinPct) fResleepWhy = "stay: battery below minpct";
        else if (!fResleepOn) fResleepWhy = "off: would resleep";
        else {
            fResleeps++;
            fResleepWhy = "resleep";
            pm->receivePowerNotification(kIOPMSleepNow);
        }
    }
    fPhase = 0;
    logCycle();
    publish();
}

/*
 * 1.2.4: power key sleeps the Mac. AppleACPIButton (26.7.3, disassembled) turns Notify(PWRB, 0x80) into power-key down and,
 * every 10 ms, asks the IOResources provider "IOPlatformPowerButtonState" (callPlatformFunction, UInt32 *state) whether the
 * button is still down; with no provider it sends key up on the first tick, 25 ms after down, which loginwindow drops as a
 * bounce ("released in 0.024 ... less than 0.35, IGNORING"). The HP EC reports the live state in EC0.VBPS bit 0 (the bit
 * _Q30/_Q31 test), so HPECWake is that provider. Thread context (AppleACPIButton's timer on its work loop).
 */

IOReturn HPECWake::powerButtonState(void *param1)
{
    if (!param1) return kIOReturnBadArgument;
    IOACPIPlatformDevice *ec = findEc();
    UInt32 v = 0;
    IOReturn r = ec ? ec->evaluateInteger("VBPS", &v) : kIOReturnNotReady;
    OSIncrementAtomic((volatile SInt32 *)&gPbsQueries);
    if (r != kIOReturnSuccess) { OSIncrementAtomic((volatile SInt32 *)&gPbsErrors); return r; }
    *(UInt32 *)param1 = v & 1;
    if (v & 1) OSIncrementAtomic((volatile SInt32 *)&gPbsDown);
    return kIOReturnSuccess;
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
        fBusyTimer = IOTimerEventSource::timerEventSource(this, &HPECWake::busyTimerFired);
        if (fBusyTimer && fWL->addEventSource(fBusyTimer) != kIOReturnSuccess) OSSafeReleaseNULL(fBusyTimer);
        fBootTimer = IOTimerEventSource::timerEventSource(this, &HPECWake::bootTimerFired);
        if (fBootTimer && fWL->addEventSource(fBootTimer) != kIOReturnSuccess) OSSafeReleaseNULL(fBootTimer);
    }
    int delay = 6;
    if (PE_parse_boot_argn("hpecwake_replay", &delay, sizeof(delay))) {
        if (delay < 0) delay = 0;
        if (delay > 600) delay = 600;
    }
    if (fBootTimer && delay > 0) fBootTimer->setTimeoutMS((uint32_t)delay * 1000U);
    { int nr = 0; if (PE_parse_boot_argn("-hpecnoresleep", &nr, sizeof(nr))) fResleepOn = false; }
    { int nr = 0; if (PE_parse_boot_argn("-hpecnoqreplay", &nr, sizeof(nr))) fQReplayOn = false; }
    { int nr = 0; if (PE_parse_boot_argn("-hpecnosleepgate", &nr, sizeof(nr))) fSleepGateOn = false; }
    { int nr = 0; if (PE_parse_boot_argn("-hpecnobusy", &nr, sizeof(nr))) fBusyOn = false; }
    int mp = fMinPct;
    if (PE_parse_boot_argn("hpecwake_minpct", &mp, sizeof(mp)) && mp >= 5 && mp <= 100) fMinPct = mp;
    attachNotifiers();
    setProperty("BootReplayDelay", (unsigned long long)delay, 32);
    setProperty("LastReplay", fReplayTxt);
    gSelf = this;
    sysctl_register_oid(&sysctl__debug_hpecwake);
    sysctl_register_oid(&sysctl__debug_hpecwake_replay);
    sysctl_register_oid(&sysctl__debug_hpecwake_status);
    sysctl_register_oid(&sysctl__debug_hpecwake_resleep);
    sysctl_register_oid(&sysctl__debug_hpecwake_busy);
    sysctl_register_oid(&sysctl__debug_hpecwake_buttons);
    setProperty("IOPlatformSleepAction", (unsigned long long)kActionPriority, 32);
    setProperty("IOPlatformQuiesceAction", (unsigned long long)kActionPriority, 32);
    setProperty("IOPlatformWakeAction", (unsigned long long)kWakePriority, 32);
    setProperty("IOPlatformActiveAction", (unsigned long long)kWakePriority, 32);
    setProperty("Version", HPECWAKE_VERSION);
    setProperty("LidFound", fLid != nullptr);
    snprintf(fBuf, sizeof(fBuf), "0x%x", (unsigned)wc);
    setProperty("WakeCapabilitySet", fBuf);
    { int bp = 0; if (PE_parse_boot_argn("hpecbtp", &bp, sizeof(bp)) && bp >= 1 && bp <= 50) fBtpPct = bp; }
    if (fBtpPct) fPmNotifier = registerSleepWakeInterest(&HPECWake::pmHandler, this);
    setProperty("BatteryTripPercent", (unsigned long long)fBtpPct, 32);
    publish();
    registerService();
    gPbsSym = OSSymbol::withCString("IOPlatformPowerButtonState");
    if (gPbsSym && findEc()) publishResource(gPbsSym, this);
    setProperty("PowerButtonStateProvider", gPbsSym && findEc() ? "published (EC0.VBPS bit 0)" : "not published (no EC0)");
    IOLog("HPECWake: " HPECWAKE_VERSION " started (wakeCap 0x%x, lid %d, boot replay in %d s)\n", (unsigned)wc, fLid != nullptr, delay);
    return true;
}

void HPECWake::stop(IOService *provider)
{
    if (gSelf == this) {
        sysctl_unregister_oid(&sysctl__debug_hpecwake_status);
        sysctl_unregister_oid(&sysctl__debug_hpecwake_resleep);
        sysctl_unregister_oid(&sysctl__debug_hpecwake_buttons);
        sysctl_unregister_oid(&sysctl__debug_hpecwake_busy);
        sysctl_unregister_oid(&sysctl__debug_hpecwake_replay);
        sysctl_unregister_oid(&sysctl__debug_hpecwake);
        gSelf = nullptr;
    }
    if (fWL && fBootTimer) { fBootTimer->cancelTimeout(); fWL->removeEventSource(fBootTimer); }
    if (fWL && fTimer) { fTimer->cancelTimeout(); fWL->removeEventSource(fTimer); }
    if (fWL && fBusyTimer) { fBusyTimer->cancelTimeout(); fWL->removeEventSource(fBusyTimer); }
    for (int i = 0; i < kNCount; i++) if (fNotif[i]) { fNotif[i]->remove(); fNotif[i] = nullptr; }
    if (fPmNotifier) { fPmNotifier->remove(); fPmNotifier = nullptr; }
    if (fBtpSet && fNub[kNBat0]) { OSNumber *z = OSNumber::withNumber(0ULL, 32); OSObject *a[1] = {z};
        if (z) { fNub[kNBat0]->evaluateObject("_BTP", nullptr, a, 1); z->release(); } fBtpSet = 0; }
    super::stop(provider);
}

void HPECWake::free()
{
    OSSafeReleaseNULL(fTimer);
    OSSafeReleaseNULL(fBootTimer);
    OSSafeReleaseNULL(fBusyTimer);
    OSSafeReleaseNULL(fEc);
    OSSafeReleaseNULL(fWL);
    OSSafeReleaseNULL(fLid);
    for (int i = 0; i < kNCount; i++) OSSafeReleaseNULL(fNub[i]);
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
    /* 1.2.1: let a running wake-timer action (ACPI _LID/_BST/_Qxx through the EC) finish before the raw-port drain.
     * Bounded: if the gate is still held after 250 ms, go on as 1.2.0 did. */
    if (fTimer) fTimer->cancelTimeout();
    if (fBusyTimer) fBusyTimer->cancelTimeout();
    if (fSleepGateOn) {
        int i = 0;
        for (; i < 50 && fTimerBusy; i++) IOSleep(5);
        if (fTimerBusy) fSleepGateMiss++;
    }
    fPhase = 0;
    fNotifyMask = 0; fBatMs = 0; fPct = -1; fAc = -1; fPolls = 0;
    fResleepWhy = "(pending)";
    fSleepMs = uptimeMs();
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
    fWakeSts23 = inb(kGpe0Sts23Port);
    fWakeEn23 = inb(kGpe0En23Port);
}

void HPECWake::onWake()
{
    if (!fArmed) return;
    fArmed = false;
    fCycles++;
    fWakeMs = uptimeMs();
    fPhase = 0;
    fGpeFired = (fWakeSts & kGpe6eMask) != 0;
    fWakeN = 0; fWakeTimedOut = false; fPromoted = false; fLidOpen = -1; fChecks = 0;
    fReason = fGpeFired ? "(pending)" : "(not EC)";
    if (fGpeFired) {
        drain(25000U, fWakeQ, &fWakeN, &fWakeTimedOut);
        clearGpe();
    }
    /* ACPI is back once the platform wake actions are done: decide from a timer */
    if (fTimer) fTimer->setTimeoutMS(80);
    /* 1.2.2: busy snapshots at +2, +8, +20, +40 s while the wake stays dark */
    if (fBusyOn && fBusyTimer) {
        fBusyStep = 0; fBusyRootMax = 0; fBusyWakeMs = fWakeMs;
        for (int i = 0; i < 4; i++) fBusySnap[i][0] = 0;
        fBusyTimer->setTimeoutMS(2000);
    }
}

/* 1.2.3: thread context (system sleep/wake interest), ACPI available. HP's _BTP = EC0.BTTP: BRC = mWh * 1000 / BDV,
 * the same call Windows' battery driver makes. Battery only; cleared (_BTP 0) on every wake. */
IOReturn HPECWake::pmHandler(void *target, void *, UInt32 msg, IOService *, void *arg, vm_size_t)
{
    HPECWake *self = static_cast<HPECWake *>(target);
    sleepWakeNote *note = static_cast<sleepWakeNote *>(arg);
    if (msg != kIOMessageSystemWillSleep && msg != kIOMessageSystemHasPoweredOn && msg != kIOMessageCanSystemSleep)
        return kIOReturnUnsupported;
    if (self && self->fBtpPct && self->fNub[kNBat0] && msg != kIOMessageCanSystemSleep) {
        uint64_t trip = 0;
        if (msg == kIOMessageSystemWillSleep) {
            int pct = -1, ac = -1; uint64_t rem = 0, full = 0;
            if (self->batteryPercent(&pct, &ac, &rem, &full) && ac == 0) {
                const uint64_t step = full * (uint64_t)self->fBtpPct / 100ULL, floor = full / 20ULL;   /* never below 5 % */
                trip = rem > step + floor ? rem - step : floor;
                if (trip >= rem) trip = 0;
            }
        }
        if (trip || self->fBtpSet) {
            OSNumber *n = OSNumber::withNumber(trip, 32);
            OSObject *a[1] = {n};
            const IOReturn r = n ? self->fNub[kNBat0]->evaluateObject("_BTP", nullptr, a, 1) : kIOReturnNoMemory;
            OSSafeReleaseNULL(n);
            self->fBtpRc = r;
            if (r == kIOReturnSuccess) { self->fBtpSet = (uint32_t)trip; if (trip) self->fBtpSets++; }
            else self->fBtpErr++;
        }
    }
    if (note && (msg == kIOMessageSystemWillSleep || msg == kIOMessageCanSystemSleep)) {
        note->returnValue = 0;
        acknowledgeSleepWakeNotification(note->powerRef);
    }
    return kIOReturnSuccess;
}

void HPECWake::busyTimerFired(OSObject *owner, IOTimerEventSource *)
{
    static const uint32_t kNextMs[4] = {6000U, 12000U, 20000U, 0U};
    HPECWake *self = OSDynamicCast(HPECWake, owner);
    if (!self || self->fBusyStep >= 4) return;
    uint32_t caps = 0xFFFFFFFFU;
    if (IOPMrootDomain *pm = getPMRootDomain()) {
        OSNumber *c = OSDynamicCast(OSNumber, pm->copyProperty("System Capabilities"));
        if (c) caps = c->unsigned32BitValue();
        OSSafeReleaseNULL(c);
    }
    char *snap = self->fBusySnap[self->fBusyStep];
    const uint64_t at = (uptimeMs() - self->fBusyWakeMs) / 1000ULL;
    if (caps != 0xFFFFFFFFU && (caps & kIOPMSystemCapabilityGraphics)) {
        snprintf(snap, sizeof(self->fBusySnap[0]), "+%llus full wake (not sampled)", at);
        self->fBusyStep = 4;
    } else {
        char b[180];
        const uint32_t rb = busyScan(b, sizeof(b));
        if (rb > self->fBusyRootMax) self->fBusyRootMax = rb;
        snprintf(snap, sizeof(self->fBusySnap[0]), "+%llus %s", at, b);
        IOLog("HPECWake: darkwake busy %s\n", snap);
        const uint32_t next = kNextMs[self->fBusyStep++];
        if (next && self->fBusyTimer) self->fBusyTimer->setTimeoutMS(next);
    }
    if (OSArray *a = OSArray::withCapacity(4)) {
        for (int i = 0; i < 4; i++)
            if (self->fBusySnap[i][0]) if (OSString *str = OSString::withCString(self->fBusySnap[i])) { a->setObject(str); str->release(); }
        self->setProperty("LastDarkWakeBusy", a);
        a->release();
    }
}

/* 1.2.1: run the _Qxx methods of the AC (0x06) and battery (0x09) queries we drained on the raw ports (pre-sleep and
 * at wake), once each, now that ACPI is back. Lid (0x0A) and power (0x30) are handled by the wake decision itself. */
void HPECWake::replayDrainedQueries()
{
    bool want06 = false, want09 = false;
    for (uint32_t i = 0; i < fPreN; i++) { want06 |= fPreQ[i] == 0x06; want09 |= fPreQ[i] == kQBattery; }
    for (uint32_t i = 0; i < fWakeN; i++) { want06 |= fWakeQ[i] == 0x06; want09 |= fWakeQ[i] == kQBattery; }
    if (!fQReplayOn || (!want06 && !want09)) return;
    IOACPIPlatformDevice *ec = findEc();
    if (!ec) { snprintf(fQReplayTxt, sizeof(fQReplayTxt), "EC0 not found"); return; }
    IOReturn r6 = kIOReturnSuccess, r9 = kIOReturnSuccess;
    if (want06) r6 = ec->evaluateObject("_Q06");
    if (want09) r9 = ec->evaluateObject("_Q09");
    fQReplays++;
    snprintf(fQReplayTxt, sizeof(fQReplayTxt), "%s%s r 0x%x 0x%x", want06 ? "Q06 " : "", want09 ? "Q09" : "",
             (unsigned)r6, (unsigned)r9);
    setProperty("LastQueryReplay", fQReplayTxt);
    setProperty("QueryReplays", (unsigned long long)fQReplays, 32);
}

void HPECWake::timerFired(OSObject *owner, IOTimerEventSource *)
{
    HPECWake *self = OSDynamicCast(HPECWake, owner);
    if (!self) return;
    self->fTimerBusy = true;
    self->timerBody();
    self->fTimerBusy = false;
}

void HPECWake::timerBody()
{
    HPECWake *self = this;
    if (self->fPhase == 1) { self->resleepPoll(); return; }
    if (self->fChecks == 0) self->replayDrainedQueries();   /* first timer run after this wake only */
    if (!self->fGpeFired) { self->fResleepWhy = "stay: not an EC wake"; self->logCycle(); self->publish(); return; }
    self->findLid();
    UInt32 lid = 1;
    bool lidOk = self->fLid && self->fLid->evaluateInteger("_LID", &lid) == kIOReturnSuccess;
    self->fLidOpen = lidOk ? (lid != 0) : -1;
    bool power = false;
    for (uint32_t i = 0; i < self->fWakeN; i++)
        if (self->fWakeQ[i] == kQPower) power = true;
    /* AppleACPIButtons re-reads _LID on this notify, so macOS's clamshell state follows the hardware */
    if (self->fLid) {
        self->fSelfNotify = true;
        self->fLid->messageClients(kIOACPIMessageDeviceNotification, (void *)(uintptr_t)0x80);
        self->fSelfNotify = false;
    }
    if (power || self->fLidOpen == 1) {
        self->fPromoted = true;
        self->fPromotions++;
        self->fReason = power ? "PowerButton" : "LidOpen";
        if (IOPMrootDomain *pm = getPMRootDomain())
            pm->requestUserActive(self, self->fReason);
        self->fResleepWhy = "stay: promoted";
        self->logCycle();
    } else if (++self->fChecks < 3) {
        /* the lid switch can lag the EC event: look twice more, 150 ms apart */
        if (self->fTimer) self->fTimer->setTimeoutMS(150);
        return;
    } else {
        self->fDarkStays++;
        self->fReason = "LidClosed: stay dark";
        /* 1.2.0: wait for the EC query's ACPI notifications, then decide whether to go back to sleep */
        if (self->fTimer) { self->fPhase = 1; self->fTimer->setTimeoutMS(500); }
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
    setProperty("ResleepEnabled", fResleepOn);
    setProperty("ResleepMinPercent", (unsigned long long)fMinPct, 32);
    setProperty("Resleeps", (unsigned long long)fResleeps, 32);
    setProperty("LastResleep", fResleepWhy);
    setProperty("LastBatteryPercent", (unsigned long long)(uint32_t)fPct, 32);
    snprintf(fBuf, sizeof(fBuf), "BAT0 %d AC %d LID %d PWRB %d HIDD %d", (int)fNotifyTotal[0], (int)fNotifyTotal[1],
             (int)fNotifyTotal[2], (int)fNotifyTotal[3], (int)fNotifyTotal[4]);
    setProperty("NotifyTotals", fBuf);
}

IOReturn HPECWake::callPlatformFunction(const OSSymbol *f, bool w, void *p1, void *p2, void *p3, void *p4)
{
    if (f) {
        if (gPbsSym && f == gPbsSym) return powerButtonState(p1);
        if (f->isEqualTo("IOPlatformSleepAction")) { onSleep(); return kIOReturnSuccess; }
        if (f->isEqualTo("IOPlatformQuiesceAction")) { onQuiesce(); return kIOReturnSuccess; }
        if (f->isEqualTo("IOPlatformActiveAction")) { onActive(); return kIOReturnSuccess; }
        if (f->isEqualTo("IOPlatformWakeAction")) { onWake(); return kIOReturnSuccess; }
    }
    return super::callPlatformFunction(f, w, p1, p2, p3, p4);
}
