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
    void free() override;
    IOReturn callPlatformFunction(const OSSymbol *functionName, bool waitForFunction,
                                  void *p1, void *p2, void *p3, void *p4) override;
private:
    static constexpr uint16_t kEcDataPort = 0x62, kEcCmdPort = 0x66;
    static constexpr uint8_t kEcObf = 0x01, kEcIbf = 0x02, kEcSciEvt = 0x20, kEcCmdQuery = 0x84;   /* ACPI QR_EC (0x80 is RD_EC) */
    static constexpr uint16_t kGpe0Sts6ePort = 0x186D;   /* FADT GPE0_BLK 0x1860 (len 32): GPE 0x6E = byte 13 bit 6 */
    static constexpr uint16_t kGpe0En6ePort = 0x187D;
    static constexpr uint8_t kGpe6eMask = 0x40;
    static constexpr uint8_t kQLid = 0x0A, kQPower = 0x30;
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
    bool fArmed = false, fGpeFired = false, fPromoted = false, fPreTimedOut = false, fWakeTimedOut = false;
    uint8_t fPreQ[kMaxQ] = {}, fWakeQ[kMaxQ] = {};
    uint32_t fPreN = 0, fWakeN = 0, fCycles = 0, fPromotions = 0, fDarkStays = 0, fChecks = 0;
    uint8_t fWakeSts = 0, fWakeEn = 0;
    int fLidOpen = -1;
    const char *fReason = "(none)";
    char fBuf[160];
};
