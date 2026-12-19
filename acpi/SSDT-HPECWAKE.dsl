/*
 * SSDT-HPECWAKE (HP ProBook 4 G1i 14): replaces SSDT-LIDWAKE.
 * SSDT-LIDWAKE put the EC GPE 0x6E on \_SB.LID, so every EC event (battery, charger, thermal) woke the
 * machine as a lid open: it woke 110 ms after sleeping and lit the screen. Here GPE 0x6E belongs to a
 * proxy device instead (as ThinkBook-14-G7-IAH's ECWK), so an EC wake is a silent DarkWake, and
 * HPECWake.kext asks for a full wake only when the lid is open or the power button was pressed.
 * Compiled with iasl 20200925 (MaciASL 1.6.5).
 */
DefinitionBlock ("", "SSDT", 2, "HPQ", "ECWAKE", 0x00001000)
{
    External (_SB_.PC00.LPCB, DeviceObj)
    Scope (\_SB.PC00.LPCB)
    {
        Device (ECWK)
        {
            Name (_HID, "HPEC0001")
            Method (_STA, 0, NotSerialized)
            {
                If (_OSI ("Darwin")) { Return (0x0F) }
                Return (Zero)
            }
            Method (_PRW, 0, NotSerialized)
            {
                If (_OSI ("Darwin")) { Return (Package (0x02) { 0x6E, 0x03 }) }
                Return (Package (0x02) { 0x6E, Zero })
            }
        }
    }
}
