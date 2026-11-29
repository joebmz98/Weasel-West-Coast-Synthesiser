// =============================================================================
// keyboard.h — WEASEL KEYS touch keyboard: 4x CAP1188 on the panel I2C bus
//
// Plug and play: the keyboard is looked for at power-up (and every couple of
// seconds while it isn't there), and if it is missing nothing else changes.
// When it is found, a touched key is played exactly like a note arriving on
// the TRS MIDI input - it goes into synth.midi (midi_notes.h):
//   - with MIDI (pitch follow) on, the oscillators follow the key's pitch
//   - every module in its MIDI trigger mode (sequencer, envelope, pulsar,
//     random) is triggered, and the envelope gate stays open while a key is held
//   - last-note priority and legato fall-back are shared with MIDI in
//
// Keys: 24 (two octaves, C to B). At octave 0 key 1 is C3 and key 13 is C4,
// the note the oscillators sit on with no transposition. The OCTAVE - / +
// pads shift the keyboard by an octave (kOctaveMin..kOctaveMax). A key that is
// held while the octave changes still releases the note it started.
//
// The four CAP1188 share the ALERT#/IRQ line (open drain, pulled up on the
// keyboard). The main loop reads them whenever IRQ is low, and every
// kPollIntervalMs anyway, so a keyboard without the IRQ wire still works.
// IRQ comes in on D13, which is USART1 TX: MIDI only receives, so the pin is
// handed back to GPIO after Serial1.begin() (see beginKeyboard()).
//
// The key -> chip/channel tables below are generated from the KiCad design
// (build/WEASEL_KEYS_KiCad, corner sockets J5/J6/J9/J10).
// =============================================================================
#pragma once
#include "Arduino.h"
#include <Wire.h>
#include "config.h"
#include "hardware.h"
#include "midi_notes.h"

namespace weasel
{
namespace keys
{
const uint8_t kChipCount = 4;
const uint8_t kKeyCount = 24;
// ADDR_COMM straps: 150k, 120k, 100k, 82k to GND
const uint8_t kChipAddress[kChipCount] = { 0x29, 0x2A, 0x2B, 0x2C };  // TL, BL, TR, BR corner

struct Pad
{
  uint8_t chip;  // index into kChipAddress
  uint8_t bit;   // CSn input = bit n-1 of Sensor Input Status
};

// chip index: 0 = TL 0x29, 1 = BL 0x2A, 2 = TR 0x2B, 3 = BR 0x2C
const Pad kKeyPads[kKeyCount] = {
  { 0, 0 },  // key  1  (TL CS1)
  { 1, 0 },  // key  2  (BL CS1)
  { 0, 1 },  // key  3  (TL CS2)
  { 1, 1 },  // key  4  (BL CS2)
  { 0, 2 },  // key  5  (TL CS3)
  { 0, 3 },  // key  6  (TL CS4)
  { 1, 2 },  // key  7  (BL CS3)
  { 0, 4 },  // key  8  (TL CS5)
  { 1, 3 },  // key  9  (BL CS4)
  { 0, 5 },  // key 10  (TL CS6)
  { 1, 4 },  // key 11  (BL CS5)
  { 0, 6 },  // key 12  (TL CS7)
  { 1, 5 },  // key 13  (BL CS6)
  { 3, 7 },  // key 14  (BR CS8)
  { 2, 7 },  // key 15  (TR CS8)
  { 3, 6 },  // key 16  (BR CS7)
  { 2, 6 },  // key 17  (TR CS7)
  { 2, 5 },  // key 18  (TR CS6)
  { 3, 5 },  // key 19  (BR CS6)
  { 2, 4 },  // key 20  (TR CS5)
  { 3, 4 },  // key 21  (BR CS5)
  { 2, 3 },  // key 22  (TR CS4)
  { 3, 3 },  // key 23  (BR CS4)
  { 2, 2 },  // key 24  (TR CS3)
};
const Pad kOctaveDown = { 3, 0 };  // BR CS1
const Pad kOctaveUp = { 3, 1 };    // BR CS2
// Inputs wired to a pad; the rest are tied to GND and switched off
const uint8_t kChannelMask[kChipCount] = { 0x7F, 0x3F, 0xFC, 0xFB };

const uint8_t kBaseNote = 48;  // key 1 at octave 0 = C3 (key 13 = C4 = no transposition)
const int8_t kOctaveMin = -2;
const int8_t kOctaveMax = 2;

// Sensitivity Control (0x1F) DELTA_SENSE bits 6:4: 0 = 128x (most sensitive) .. 7 = 1x.
// The CAP1188 default is 2 (32x). Raise it if keys trigger without a touch, lower it
// if they need a firm press. Bits 3:0 keep the default base shift.
const uint8_t kSensitivity = 0x2F;

// CAP1188 registers
const uint8_t REG_MAIN = 0x00;          // bit 0 INT: cleared to release ALERT# and the latched status
const uint8_t REG_INPUT_STATUS = 0x03;  // one bit per CS input
const uint8_t REG_SENSITIVITY = 0x1F;
const uint8_t REG_INPUT_ENABLE = 0x21;
const uint8_t REG_CALIBRATE = 0x26;
const uint8_t REG_INT_ENABLE = 0x27;
const uint8_t REG_REPEAT_ENABLE = 0x28;
const uint8_t REG_MULTI_TOUCH = 0x2A;   // default blocks all but one touch: allow chords / legato
const uint8_t REG_PRODUCT_ID = 0xFD;
const uint8_t kProductId = 0x50;        // CAP1188
}  // namespace keys

class Keyboard
{
 public:
  static const unsigned long kPollIntervalMs = 40;    // read even without an IRQ
  static const unsigned long kIrqMinIntervalMs = 2;   // IRQ held low: don't hog the bus
  static const unsigned long kProbeIntervalMs = 2000;

  bool chipPresent[keys::kChipCount] = { false };
  int8_t octave = 0;

  bool present() const
  {
    for (uint8_t c = 0; c < keys::kChipCount; c++)
      if (chipPresent[c]) return true;
    return false;
  }

  // After Wire.begin() (Leds::begin) and beginMidi()
  WEASEL_NOINLINE void begin(unsigned long now)
  {
    pinMode(pins::kKeysIrq, INPUT_PULLUP);  // takes D13 back from USART1 TX (MIDI is RX only)
    probe(now);
  }

  // Main loop. Returns true when a key was pressed or released (for the editor's activity LED).
  WEASEL_NOINLINE bool poll(MidiNotes& notes, unsigned long now)
  {
    if (!present())
    {
      if (now - lastProbe_ >= kProbeIntervalMs) probe(now);
      return false;
    }
    const bool irq = digitalRead(pins::kKeysIrq) == LOW;
    const unsigned long since = now - lastRead_;
    if (since < (irq ? kIrqMinIntervalMs : kPollIntervalMs)) return false;
    lastRead_ = now;

    // Per chip: the status latched since the last read (catches taps shorter than a
    // poll), then clear INT, then the inputs touched right now.
    uint8_t latched[keys::kChipCount] = { 0 }, current[keys::kChipCount] = { 0 };
    for (uint8_t c = 0; c < keys::kChipCount; c++)
    {
      if (!chipPresent[c]) continue;
      const uint8_t a = keys::kChipAddress[c];
      if (!read(a, keys::REG_INPUT_STATUS, latched[c]) || !write(a, keys::REG_MAIN, 0x00) ||
          !read(a, keys::REG_INPUT_STATUS, current[c]))
      {
        unplugged(notes, now);
        return true;
      }
    }

    bool changed = false;
    // Octave pads act on the touch, not the release
    if (rose(keys::kOctaveDown, latched, current, octDownWas_))
    {
      if (octave > keys::kOctaveMin) octave--;
      changed = true;
    }
    if (rose(keys::kOctaveUp, latched, current, octUpWas_))
    {
      if (octave < keys::kOctaveMax) octave++;
      changed = true;
    }

    for (uint8_t k = 0; k < keys::kKeyCount; k++)
    {
      const keys::Pad& p = keys::kKeyPads[k];
      const bool now_ = (current[p.chip] >> p.bit) & 1;
      const bool seen = ((latched[p.chip] >> p.bit) & 1) || now_;
      const bool was = (held_ >> k) & 1;
      if (!was && seen)
      {
        noteOf_[k] = (uint8_t)(keys::kBaseNote + 12 * octave + k);
        notes.noteOn(noteOf_[k]);
        changed = true;
        if (now_)
          held_ |= (1UL << k);
        else
          notes.noteOff(noteOf_[k]);  // touched and let go between two reads: a short note
      }
      else if (was && !now_)
      {
        notes.noteOff(noteOf_[k]);
        held_ &= ~(1UL << k);
        changed = true;
      }
    }
    return changed;
  }

 private:
  static bool write(uint8_t addr, uint8_t reg, uint8_t value)
  {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission() == 0;
  }

  static bool read(uint8_t addr, uint8_t reg, uint8_t& value)
  {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(addr, (uint8_t)1) != 1) return false;
    value = Wire.read();
    return true;
  }

  static bool initChip(uint8_t addr, uint8_t mask)
  {
    uint8_t id = 0;
    if (!read(addr, keys::REG_PRODUCT_ID, id) || id != keys::kProductId) return false;
    return write(addr, keys::REG_INPUT_ENABLE, mask) && write(addr, keys::REG_MULTI_TOUCH, 0x00) &&
           write(addr, keys::REG_REPEAT_ENABLE, 0x00) &&  // one interrupt per touch / release
           write(addr, keys::REG_SENSITIVITY, keys::kSensitivity) && write(addr, keys::REG_INT_ENABLE, mask) &&
           write(addr, keys::REG_CALIBRATE, mask) && write(addr, keys::REG_MAIN, 0x00);
  }

  void probe(unsigned long now)
  {
    lastProbe_ = now;
    for (uint8_t c = 0; c < keys::kChipCount; c++)
    {
      chipPresent[c] = initChip(keys::kChipAddress[c], keys::kChannelMask[c]);
#if WEASEL_DEBUG
      if (chipPresent[c])
      {
        Serial.print("KEYS: CAP1188 found at 0x");
        Serial.println(keys::kChipAddress[c], HEX);
      }
#endif
    }
    held_ = 0;
    octDownWas_ = octUpWas_ = false;
  }

  // An I2C error mid-play: let go of every key so nothing hangs, look again later
  void unplugged(MidiNotes& notes, unsigned long now)
  {
    for (uint8_t k = 0; k < keys::kKeyCount; k++)
      if ((held_ >> k) & 1) notes.noteOff(noteOf_[k]);
    held_ = 0;
    for (uint8_t c = 0; c < keys::kChipCount; c++) chipPresent[c] = false;
    lastProbe_ = now;
#if WEASEL_DEBUG
    Serial.println("KEYS: keyboard lost");
#endif
  }

  bool rose(const keys::Pad& p, const uint8_t* latched, const uint8_t* current, bool& was)
  {
    const bool on = (((latched[p.chip] | current[p.chip]) >> p.bit) & 1) && chipPresent[p.chip];
    const bool r = on && !was;
    was = ((current[p.chip] >> p.bit) & 1);
    return r;
  }

  uint32_t held_ = 0;
  uint8_t noteOf_[keys::kKeyCount] = { 0 };
  bool octDownWas_ = false, octUpWas_ = false;
  unsigned long lastRead_ = 0;
  unsigned long lastProbe_ = 0;
};
}  // namespace weasel
