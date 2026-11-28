// i.MX RT ADC1 (0x400C4000), just what the Teensy core's analogRead() uses:
// calibration (GC.CAL), HC0 to start a conversion, HS.COCO0 and R0.
//
// Renode's IMXRT_ADC crashes on any channel above 7: TriggerConversion
// stores the result in cdata[channel] but cdata has one entry per trigger
// (8), not per channel (16). The Teensy reads A2/A6 on channels 12/15.
// C#, not a Python peripheral: analogRead() touches it four times a read and
// the VCU reads four channels a loop, which in Python was ~40% of the
// emulated time.
//
// Inputs are 10 bit counts (the Teensy default resolution), settable from
// the monitor at offset 0x1000 + 4*channel, e.g. press the brake:
//   sysbus WriteDoubleWord 0x400C4004 900        (A10 is channel 1)
using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    public class IMXRT_ADC_VCU : IDoubleWordPeripheral, IKnownSize
    {
        public IMXRT_ADC_VCU()
        {
            Reset();
        }

        public long Size => 0x4000;

        public uint ReadDoubleWord(long offset)
        {
            if(offset >= InputsOffset)
            {
                return Input((offset - InputsOffset) / 4);
            }
            switch(offset)
            {
                case HC0: return hc0;
                case HS: return hs;
                case R0:
                    hs &= ~COCO0;
                    return r0;
                case GC: return gc;
                default: return 0; // GS: calibration never fails
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(offset >= InputsOffset)
            {
                var channel = (offset - InputsOffset) / 4;
                if(channel < inputs.Length)
                {
                    inputs[channel] = value;
                }
                return;
            }
            switch(offset)
            {
                case HC0:
                    hc0 = value;
                    var channel = value & 0x1F;
                    if(channel != 0x1F) // 0x1F: conversion disabled
                    {
                        r0 = Input(channel) & 0xFFF;
                        hs |= COCO0;
                    }
                    break;
                case GC:
                    gc = value & ~CAL; // calibration finishes at once
                    break;
            }
        }

        public void Reset()
        {
            hc0 = hs = r0 = gc = 0;
            inputs = new uint[32];
            // VCU rev5 defaults: BSPD healthy, brake released
            inputs[12] = 0;   // A2  BSPD FAULT_HIGH, low = no fault
            inputs[15] = 990; // A6  BSPD Hall_OK_HIGH
            inputs[0] = 990;  // A7  BSPD BSE_OK_HIGH
            inputs[1] = 130;  // A10 brake, START_BRAKE_PEDAL
        }

        private uint Input(long channel)
        {
            return channel < inputs.Length ? inputs[channel] : 0;
        }

        private uint hc0, hs, r0, gc;
        private uint[] inputs;

        private const long HC0 = 0x00, HS = 0x20, R0 = 0x24, GC = 0x48;
        private const long InputsOffset = 0x1000;
        private const uint CAL = 1u << 7;
        private const uint COCO0 = 1u << 0;
    }
}
