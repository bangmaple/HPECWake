/*
 * HPECWake: EC wake filter for the HP ProBook 4 G1i 14 (Arrow Lake-H), modelled on
 * ThinkBookECWake (Fromnowon/ThinkBook-14-G7-IAH-Hackintosh, MIT).
 *
 * SSDT-HPECWAKE moves the EC's GPE 0x6E from the lid (SSDT-LIDWAKE) to a proxy device ECWK
 * (_HID "HPEC0001"), so an EC wake is a silent DarkWake instead of a "LID" full wake. This
 * driver drains pending EC queries before sleep (a pending SCI woke the machine 110 ms after
 * it slept) and, after an EC wake, asks for a full wake only when the lid is really open
 * (\_SB.LID._LID) or the EC reported the power button (_Q30). HP EC: lid = _Q0A, power = _Q30.
 *
 * 1.1.0 (2026-12-15) boot replay: on every boot EC0._REG -> ECRI aborts at ITLB (a 16-bit EC read of BFC
 * that fails with "cannot translate ACPI object 14" before ECEnabler's route is live), so the rest of ECRI
 * (SBTN, PRIT -> UDTS(1,0) = DDPL + TM06 -> PT04 -> GSWS SW-SMI 0xB1/0xB7) never runs at boot. An AC replug
 * runs the same UDTS chain from _Q06 and clears the 100 MHz GPU clamp. The driver re-runs the skipped tail
 * of ECRI once EC multi-byte reads work (boot-arg hpecwake_replay=<s>, default 6, 0 = off), and offers
 * debug.hpecwake.replay (write 1 = ECRI tail, 2 = TM06 only (SW-SMI, no RAPL write), 3 = _Q06) and
 * debug.hpecwake.status.
 *
 * 1.2.0 (2026-12-16) battery-only EC wakes go straight back to sleep. On battery the HP EC raises _Q09
 * (Notify BAT0 0x80) at every 1 % step of the charge; GPE 0x6E is the only EC wake GPE (lid _Q0A, power
 * _Q30, AC _Q06 share it), so each step was a 8-40 s DarkWake (powerd "Wait for Device enumeration").
 * The driver now listens to the ACPI notifications of BAT0/AC/LID/PWRB/HIDD (IOService general interest),
 * and after an EC wake with the lid closed, a BAT0 notification and nothing else, on battery (AC._PSR 0)
 * and above hpecwake_minpct (default 20 %, from BAT0._BST/_BIX), in a dark wake, it asks for sleep
 * (receivePowerNotification(kIOPMSleepNow), the same demand sleep as the Apple menu). Off: boot-arg
 * -hpecnoresleep, or sudo sysctl debug.hpecwake.resleep=0. Logs one "HPECWake: ecwake" line per EC wake.
 *
 * 1.2.1 (2026-12-16, kext audit) (a) EC queries this driver drains itself (pre-sleep drain and the wake drain run
 * QR_EC on the raw ports) never reach ACPI, so their _Qxx method never ran: an AC plug/unplug during or just before
 * sleep lost _Q06 (AC Notify + UDTS/TM06 SW-SMI, the GPU-clamp/RAPL path) and battery steps lost _Q09. After the
 * wake, once ACPI is back (wake timer), each distinct drained 0x06/0x09 is now run as EC0._Q06/_Q09, once.
 * Off: -hpecnoqreplay. (b) the sleep action waits (bounded, 250 ms) for a running wake-timer action
 * (ACPI _LID/_BST evaluation) before it drives the EC ports, so the raw-port drain cannot interleave with an ACPI EC
 * transaction of our own timer. Off: -hpecnosleepgate.
 */
#pragma once
#include <IOKit/IOService.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/acpi/IOACPIPlatformDevice.h>

class HPECWake : public IOService {
    OSDeclareDefaultStructors(HPECWake)
public:
    bool start(IOService *provider) override;
    void stop(IOService *provider) override;
    IOReturn powerButtonState(void *param1);   /* 1.2.4: IOResources "IOPlatformPowerButtonState" */
    void free() override;
    IOReturn callPlatformFunction(const OSSymbol *functionName, bool waitForFunction,
                                  void *p1, void *p2, void *p3, void *p4) override;
private:
    static constexpr uint16_t kEcDataPort = 0x62, kEcCmdPort = 0x66;
    static constexpr uint8_t kEcObf = 0x01, kEcIbf = 0x02, kEcSciEvt = 0x20, kEcCmdQuery = 0x84;   /* ACPI QR_EC (0x80 is RD_EC) */
    static constexpr uint16_t kGpe0Sts6ePort = 0x186D;   /* FADT GPE0_BLK 0x1860 (len 32): GPE 0x6E = byte 13 bit 6 */
    static constexpr uint16_t kGpe0En6ePort = 0x187D;
    static constexpr uint8_t kGpe6eMask = 0x40;
    static constexpr uint16_t kGpe0Sts23Port = 0x1864, kGpe0En23Port = 0x1874;   /* GPE 0x23 = byte 4 bit 3 (read only) */
    static constexpr uint8_t kGpe23Mask = 0x08;
    static constexpr uint8_t kQLid = 0x0A, kQPower = 0x30, kQBattery = 0x09;
    static constexpr uint32_t kActionPriority = 40000U;  /* sleep/quiesce after S0ixStandby (32768) */
    static constexpr uint32_t kWakePriority = 20000U;
    static constexpr uint32_t kMaxQ = 32;

    static uint8_t inb(uint16_t p) { uint8_t v; __asm__ volatile("inb %1, %0" : "=a"(v) : "Nd"(p)); return v; }
    static void outb(uint16_t p, uint8_t v) { __asm__ volatile("outb %0, %1" : : "a"(v), "Nd"(p)); }

    void drain(uint32_t ibfWaitUs, uint8_t *buf, uint32_t *count, bool *timedOut);
    void clearGpe() { if (inb(kGpe0Sts6ePort) != 0xFF) outb(kGpe0Sts6ePort, kGpe6eMask); }
    void onSleep(); void onQuiesce(); void onActive(); void onWake();
    static void timerFired(OSObject *owner, IOTimerEventSource *);
    void findLid();
    void publish();
    /* 1.2.0: ACPI notification capture + battery-only fast re-sleep */
    enum { kNBat0 = 0, kNAc, kNLid, kNPwrb, kNHidd, kNCount };
    static IOReturn notifyHandler(void *target, void *ref, UInt32 type, IOService *prov, void *arg, vm_size_t sz);
    IOACPIPlatformDevice *findNamed(const char *name);
    void attachNotifiers();
    void resleepPoll();
    bool batteryPercent(int *pct, int *acOnline, uint64_t *remOut = nullptr, uint64_t *fullOut = nullptr);
    /* 1.2.3: opt-in battery trip point (hpecbtp=N): BAT0._BTP(remaining - N % of full) while asleep, _BTP(0) after */
    static IOReturn pmHandler(void *target, void *ref, UInt32 msg, IOService *prov, void *arg, vm_size_t sz);
    IONotifier *fPmNotifier = nullptr;
    int fBtpPct = 0; uint32_t fBtpSet = 0, fBtpSets = 0, fBtpErr = 0; IOReturn fBtpRc = 0;
    void logCycle();
    IONotifier *fNotif[kNCount] = {};
    IOACPIPlatformDevice *fNub[kNCount] = {};
    volatile UInt32 fNotifyMask = 0;
    volatile SInt32 fNotifyTotal[kNCount] = {};
    UInt32 fNotifyLast[kNCount] = {};
    volatile bool fSelfNotify = false;
    uint64_t fSleepMs = 0, fWakeMs = 0, fBatMs = 0;
    uint8_t fWakeSts23 = 0, fWakeEn23 = 0;
    int fPhase = 0, fPct = -1, fAc = -1;
    uint32_t fPolls = 0, fResleeps = 0;
    const char *fResleepWhy = "(none)";
public:
    bool fResleepOn = true;
    int fMinPct = 20;
    const char *resleepWhy() const { return fResleepWhy; }
    bool qReplayOn() const { return fQReplayOn; }
    bool sleepGateOn() const { return fSleepGateOn; }
    unsigned qReplays() const { return fQReplays; }
    unsigned sleepGateMiss() const { return fSleepGateMiss; }
    const char *qReplayText() const { return fQReplayTxt; }
    unsigned resleeps() const { return fResleeps; }
    unsigned cycles() const { return fCycles; }
    int notifyTotal(int i) const { return (i >= 0 && i < kNCount) ? (int)fNotifyTotal[i] : 0; }
public:
    int runReplay(int mode);           /* called with the work loop gate held */
    int requestReplay(int mode);       /* any thread: runs runReplay on the work loop */
    const char *replayText() const { return fReplayTxt; }
    unsigned replayCount() const { return fReplays; }
private:
    static void bootTimerFired(OSObject *owner, IOTimerEventSource *);
    static IOReturn replayAction(OSObject *owner, void *mode, void *res, void *, void *);
    IOACPIPlatformDevice *findEc();
    IOTimerEventSource *fBootTimer = nullptr;
    IOACPIPlatformDevice *fEc = nullptr;
    unsigned fReplays = 0, fBootTries = 0;
    char fReplayTxt[384] = "(no replay yet)";

    IOACPIPlatformDevice *fAcpi = nullptr, *fLid = nullptr;
    IOWorkLoop *fWL = nullptr;
    IOTimerEventSource *fTimer = nullptr;
    bool fQReplayOn = true, fSleepGateOn = true;
    unsigned fQReplays = 0, fSleepGateMiss = 0;
    char fQReplayTxt[48] = "(none)";
    void replayDrainedQueries();
    void timerBody();
    volatile bool fTimerBusy = false;
    bool fArmed = false, fGpeFired = false, fPromoted = false, fPreTimedOut = false, fWakeTimedOut = false;
    uint8_t fPreQ[kMaxQ] = {}, fWakeQ[kMaxQ] = {};
    uint32_t fPreN = 0, fWakeN = 0, fCycles = 0, fPromotions = 0, fDarkStays = 0, fChecks = 0;
    uint8_t fWakeSts = 0, fWakeEn = 0;
    int fLidOpen = -1;
    const char *fReason = "(none)";
    char fBuf[160];
    /* 1.2.2: IOKit busy snapshots during the dark wake (powerd's "PM configd - Wait for Device enumeration" CPU
     * assertion waits for the registry to go quiet, 45 s timeout, and cancels every earlier sleep request) */
    static void busyTimerFired(OSObject *owner, IOTimerEventSource *);
    IOTimerEventSource *fBusyTimer = nullptr;
    bool fBusyOn = true;
    uint32_t fBusyStep = 0, fBusyRootMax = 0;
    uint64_t fBusyWakeMs = 0;
    char fBusySnap[4][200] = {};
public:
    static uint32_t busyScan(char *out, size_t sz);
    void buttonsScan(char *out, size_t sz);   /* 1.2.3d1: debug.hpecwake.buttons (power key diagnosis) */
    void btpStatus(char *b, size_t sz) const {
        snprintf(b, sz, "btp %d%% active %u mWh sets %u errors %u last rc 0x%x", fBtpPct, fBtpSet, fBtpSets, fBtpErr, (unsigned)fBtpRc); }
    const char *busySnap(int i) const { return (i >= 0 && i < 4) ? fBusySnap[i] : ""; }
};
