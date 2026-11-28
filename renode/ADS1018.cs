// TI ADS1018 12-bit SPI ADC, enough of it for the VCU's pedal/steering reads.
// Loaded at runtime by teensy41.resc (Renode compiles it) and attached to
// LPSPI4 chip select 0, which is how VCU rev5 wires it (through a TXB0104).
//
// Every 16 bit frame clocks a config word in and the last finished
// conversion out (datasheet SBAS526D 8.5.7.2). A config with SS (bit 15)
// set starts a single-shot conversion on the channel in MUX (bits 14:12,
// 4..7 = single-ended AIN0..3). That's what the VCU's driver does
// (include/ads1018.hpp): each frame collects one channel and starts the next.
//
// It keeps the chip's timing too, as the slowest chip: a conversion takes
// 337 us (3300 SPS, the data rate up to 10% slow). A frame sooner gets the
// previous result, and a start then is ignored (8.4.2.1), as the real one
// would. Both are logged as errors ("ADS1018 would ...") and fail the tests.
// Its time is the DWT model's (CortexM7_DWT.cs), the emulated CPU's to the
// instruction: Renode's machine time only moves on between quanta.
//
// Channel values are 12 bit codes (0..2047), as the driver returns them, so
// they compare directly with the calibration in parameters.hpp:
//   sysbus.lpspi4.ads1018 AIN0 900
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.SPI;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.SPI
{
    public class ADS1018 : ISPIPeripheral
    {
        // `dwt`: the CortexM7_DWT model, for the time to the instruction
        public ADS1018(IPeripheral dwt)
        {
            var elapsed = dwt.GetType().GetProperty("ElapsedMicroseconds");
            now = () => TimeInterval.FromMicroseconds((ulong)elapsed.GetValue(dwt));
            Reset();
        }

        // Defaults: pedals released, steering centred (VCU parameters.hpp)
        public int AIN0 { get; set; } = 670;  // APPS (firmware "APPS1")
        public int AIN1 { get; set; } = 450;  // APPS (firmware "APPS2")
        public int AIN2 { get; set; } = 0;    // BSE (not read by firmware)
        public int AIN3 { get; set; } = 1024; // steering

        // Frames that came too soon: the read was stale, or the start ignored
        public int Violations { get; private set; }

        public byte Transmit(byte data)
        {
            if(index == 0)
            {
                // The result is locked in when the frame starts (8.5.2)
                Finish();
                if(converting)
                {
                    Violation("return the previous result: read {0} us into a {1} us conversion",
                              (Now - startedAt).TotalMicroseconds, ConversionMicroseconds);
                }
            }
            // Renode's LPSPI shifts a frame out least significant byte first
            // and assembles the response the same way, so stay consistent
            var response = (byte)(output >> (8 * index));
            if(index < 2)
            {
                input |= (uint)data << (8 * index);
            }
            index++;
            return response;
        }

        public void FinishTransmission()
        {
            if(index >= 2)
            {
                var config = (ushort)input;
                var mux = (config >> 12) & 0x7;
                if((config & 0x8000) != 0 && mux >= 4)
                {
                    if(converting)
                    {
                        Violation("ignore a start on AIN{0}: a conversion is running", mux - 4);
                    }
                    else
                    {
                        pending = (ushort)(Clamp(Channel(mux - 4)) << 4);
                        converting = true;
                        startedAt = Now;
                        this.Log(LogLevel.Noisy, "Conversion on AIN{0}: 0x{1:X4}", mux - 4, pending);
                    }
                }
            }
            index = 0;
            input = 0;
        }

        public void Reset()
        {
            index = 0;
            input = 0;
            output = 0;
            pending = 0;
            converting = false;
        }

        private void Finish()
        {
            if(converting && Now - startedAt >= TimeInterval.FromMicroseconds(ConversionMicroseconds))
            {
                output = pending;
                converting = false;
            }
        }

        private void Violation(string format, params object[] args)
        {
            Violations++;
            this.Log(LogLevel.Error, "ADS1018 would " + format, args);
        }

        private int Channel(int n)
        {
            switch(n)
            {
                case 0: return AIN0;
                case 1: return AIN1;
                case 2: return AIN2;
                default: return AIN3;
            }
        }

        // 12 bit two's complement, left justified; the VCU clamps negatives to 0
        private static int Clamp(int code)
        {
            return code < -2048 ? -2048 : (code > 2047 ? 2047 : code);
        }

        private TimeInterval Now => now();

        private const ulong ConversionMicroseconds = 337;

        private readonly System.Func<TimeInterval> now;
        private int index;
        private uint input;
        private ushort output;
        private ushort pending;
        private bool converting;
        private TimeInterval startedAt;
    }
}
