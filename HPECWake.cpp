#include "HPECWake.hpp"
#include <IOKit/IOLib.h>
#include <IOKit/pwr_mgt/RootDomain.h>
#include <IOKit/acpi/IOACPITypes.h>
#include <libkern/libkern.h>

#define super IOService
OSDefineMetaClassAndStructors(HPECWake, IOService)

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
    }
    setProperty("IOPlatformSleepAction", (unsigned long long)kActionPriority, 32);
    setProperty("IOPlatformQuiesceAction", (unsigned long long)kActionPriority, 32);
    setProperty("IOPlatformWakeAction", (unsigned long long)kWakePriority, 32);
    setProperty("IOPlatformActiveAction", (unsigned long long)kWakePriority, 32);
    setProperty("Version", "1.0.0");
    setProperty("LidFound", fLid != nullptr);
    snprintf(fBuf, sizeof(fBuf), "0x%x", (unsigned)wc);
    setProperty("WakeCapabilitySet", fBuf);
    publish();
    registerService();
    IOLog("HPECWake: 1.0.0 started (wakeCap 0x%x, lid %d)\n", (unsigned)wc, fLid != nullptr);
    return true;
}

void HPECWake::stop(IOService *provider)
{
    if (fWL && fTimer) { fTimer->cancelTimeout(); fWL->removeEventSource(fTimer); }
    super::stop(provider);
}

void HPECWake::free()
{
    OSSafeReleaseNULL(fTimer);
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
