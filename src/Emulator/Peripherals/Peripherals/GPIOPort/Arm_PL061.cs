//
// Copyright (c) 2026 Soumyajyotii Ssarkar
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure.Registers;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.Miscellaneous;

namespace Antmicro.Renode.Peripherals.GPIOPort
{
    // Model of the ARM PrimeCell PL061 GPIO (ARM DDI 0190B): eight pins, an address-masked
    // data register, edge and level interrupt detection with one combined interrupt output,
    // and the PrimeCell identification registers. The integration test registers and the
    // hardware control interface signals are not modelled.
    [AllowedTranslations(AllowedTranslation.ByteToDoubleWord | AllowedTranslation.WordToDoubleWord)]
    public class Arm_PL061 : BaseGPIOPort, IDoubleWordPeripheral, IKnownSize, IProvidesRegisterCollection<DoubleWordRegisterCollection>
    {
        public Arm_PL061(IMachine machine) : base(machine, NumberOfPins)
        {
            idHelper = new PrimeCellIDHelper((int)Size, IdentificationBytes, this);
            RegistersCollection = new DoubleWordRegisterCollection(this);
            DefineRegisters();
            Reset();
        }

        public uint ReadDoubleWord(long offset)
        {
            if(offset < DataWindowEnd)
            {
                // Reads have no side effects, which the byte access translation relies on.
                return (uint)(Pad & DataMask(offset));
            }
            if(offset >= IdentificationStart)
            {
                return idHelper.Read(offset);
            }
            return RegistersCollection.Read(offset);
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(offset < DataWindowEnd)
            {
                WriteData(DataMask(offset), (byte)value);
                return;
            }
            if(offset >= IdentificationStart)
            {
                this.LogUnhandledWrite(offset, value);
                return;
            }
            RegistersCollection.Write(offset, value);
        }

        public override void OnGPIO(int number, bool value)
        {
            if(!CheckPinNumber(number))
            {
                return;
            }
            var bit = (byte)(1 << number);
            inputLevel = value ? (byte)(inputLevel | bit) : (byte)(inputLevel & ~bit);
            this.Log(LogLevel.Noisy, "Input pin {0} set to {1}", number, value);
            // The inherited State array is not used: the external level must survive a device reset.
            UpdatePins();
        }

        public override void Reset()
        {
            // The order matters with loop-back wiring: registers first, so that pins lowered by
            // base.Reset() cannot be driven again from stale register values.
            RegistersCollection.Reset();
            outputLatch = 0;
            base.Reset();
            // Discard edges latched by re-entrant calls while the pins were lowered.
            edgeLatch = 0;
            previousPad = Pad;
            UpdateInterrupt();
        }

        public long Size => 0x1000;

        public DoubleWordRegisterCollection RegistersCollection { get; }

        [DefaultInterrupt]
        public GPIO IRQ { get; } = new GPIO();

        private void DefineRegisters()
        {
            // Bits 31:8 are reserved in every register. They are silent because a byte access at
            // lanes 1-3 reaches them through the access translation.
            Registers.Direction.Define(this)
                .WithValueField(0, 8, out direction, name: "GPIODIR",
                    writeCallback: (_, __) => UpdatePins())
                .WithReservedBits(8, 24, silent: true);

            Registers.InterruptSense.Define(this)
                .WithValueField(0, 8, out interruptSense, name: "GPIOIS",
                    writeCallback: (_, __) => UpdateInterrupt())
                .WithReservedBits(8, 24, silent: true);

            Registers.InterruptBothEdges.Define(this)
                .WithValueField(0, 8, out interruptBothEdges, name: "GPIOIBE",
                    writeCallback: (_, __) => UpdateInterrupt())
                .WithReservedBits(8, 24, silent: true);

            Registers.InterruptEvent.Define(this)
                .WithValueField(0, 8, out interruptEvent, name: "GPIOIEV",
                    writeCallback: (_, __) => UpdateInterrupt())
                .WithReservedBits(8, 24, silent: true);

            Registers.InterruptMask.Define(this)
                .WithValueField(0, 8, out interruptMask, name: "GPIOIE",
                    writeCallback: (_, __) => UpdateInterrupt())
                .WithReservedBits(8, 24, silent: true);

            Registers.RawInterruptStatus.Define(this)
                .WithValueField(0, 8, FieldMode.Read, name: "GPIORIS",
                    valueProviderCallback: _ => RawStatus)
                .WithReservedBits(8, 24, silent: true)
                .WithWriteCallback((_, value) =>
                    this.Log(LogLevel.Warning, "Write of 0x{0:X} to the read-only GPIORIS register ignored", value));

            Registers.MaskedInterruptStatus.Define(this)
                .WithValueField(0, 8, FieldMode.Read, name: "GPIOMIS",
                    valueProviderCallback: _ => MaskedStatus)
                .WithReservedBits(8, 24, silent: true)
                .WithWriteCallback((_, value) =>
                    this.Log(LogLevel.Warning, "Write of 0x{0:X} to the read-only GPIOMIS register ignored", value));

            // Write-only: the latch cleared here is edgeLatch, not this field's storage.
            Registers.InterruptClear.Define(this)
                .WithValueField(0, 8, FieldMode.Write, name: "GPIOIC",
                    writeCallback: (_, value) => ClearEdges((byte)value))
                .WithReservedBits(8, 24, silent: true);

            Registers.ModeControlSelect.Define(this)
                .WithValueField(0, 8, out modeControl, name: "GPIOAFSEL",
                    writeCallback: (_, __) => UpdatePins())
                .WithReservedBits(8, 24, silent: true);
        }

        private void WriteData(byte mask, byte value)
        {
            var writable = (byte)(mask & direction.Value);
            outputLatch = (byte)((outputLatch & ~writable) | (value & writable));
            var ignored = (byte)(mask & ~direction.Value);
            if(ignored != 0)
            {
                this.Log(LogLevel.Noisy, "GPIODATA write to input pins 0x{0:X2} ignored", ignored);
            }
            UpdatePins();
        }

        private void UpdatePins()
        {
            var pad = Pad;
            var changed = (byte)(pad ^ previousPad);
            if(changed != 0)
            {
                // Edge-sensed pins only. Both edges if GPIOIBE is set, otherwise only a change to
                // the GPIOIEV level. Edges are latched whether or not the pin is unmasked.
                var qualifying = (byte)(changed & ~interruptSense.Value
                    & (interruptBothEdges.Value | ~(pad ^ interruptEvent.Value)));
                edgeLatch |= qualifying;
                // State is committed before any GPIO is driven, because GPIO.Set calls receivers
                // synchronously and loop-back wiring re-enters this method.
                previousPad = pad;
                this.Log(LogLevel.Noisy, "Pad 0x{0:X2}, changed 0x{1:X2}, new edges 0x{2:X2}", pad, changed, qualifying);
            }
            UpdateInterrupt();
            DriveOutputs();
        }

        private void UpdateInterrupt()
        {
            var assert = MaskedStatus != 0;
            if(IRQ.IsSet != assert)
            {
                this.Log(LogLevel.Noisy, "GPIOINTR {0}", assert ? "asserted" : "deasserted");
            }
            IRQ.Set(assert);
        }

        private void DriveOutputs()
        {
            var levels = OutputLevels;
            for(var n = 0; n < NumberOfPins; n++)
            {
                Connections[n].Set((levels & (1 << n)) != 0);
            }
        }

        private void ClearEdges(byte value)
        {
            edgeLatch &= (byte)~value;
            this.Log(LogLevel.Noisy, "Edge latches cleared 0x{0:X2}", value);
            UpdateInterrupt();
        }

        // Pins driven by software: outputs in GPIODIR that are not in hardware mode (GPIOAFSEL).
        private byte DrivenMask => (byte)(direction.Value & ~modeControl.Value);

        private byte Pad => (byte)((outputLatch & DrivenMask) | (inputLevel & ~DrivenMask));

        // A bit is 1 where the pad equals the GPIOIEV level.
        private byte LevelStatus => (byte)~(Pad ^ interruptEvent.Value);

        private byte RawStatus => (byte)((edgeLatch & ~interruptSense.Value) | (LevelStatus & interruptSense.Value));

        private byte MaskedStatus => (byte)(RawStatus & interruptMask.Value);

        private byte OutputLevels => (byte)(outputLatch & DrivenMask);

        // Address bits PADDR[9:2] select which GPIODATA bits an access affects.
        private static byte DataMask(long offset) => (byte)(offset >> 2);

        private byte outputLatch;
        private byte inputLevel;
        private byte previousPad;
        private byte edgeLatch;

        private IValueRegisterField direction;
        private IValueRegisterField interruptSense;
        private IValueRegisterField interruptBothEdges;
        private IValueRegisterField interruptEvent;
        private IValueRegisterField interruptMask;
        private IValueRegisterField modeControl;

        private readonly PrimeCellIDHelper idHelper;

        private const int NumberOfPins = 8;
        private const long DataWindowEnd = 0x400;
        private const long IdentificationStart = 0xFE0;

        private static readonly byte[] IdentificationBytes =
        {
            0x61, 0x10, 0x04, 0x00, // GPIOPeriphID0-3
            0x0D, 0xF0, 0x05, 0xB1  // GPIOPCellID0-3
        };

        private enum Registers : long
        {
            // 0x000-0x3FC is the GPIODATA window, decoded in ReadDoubleWord and WriteDoubleWord.
            Direction = 0x400,
            InterruptSense = 0x404,
            InterruptBothEdges = 0x408,
            InterruptEvent = 0x40C,
            InterruptMask = 0x410,
            RawInterruptStatus = 0x414,
            MaskedInterruptStatus = 0x418,
            InterruptClear = 0x41C,
            ModeControlSelect = 0x420,
            // 0xFE0-0xFFC are the identification registers, served by idHelper.
        }
    }
}
