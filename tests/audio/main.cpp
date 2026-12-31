// A 440 Hz sine wave sent to I2S (SAI1 via DMA) and to the USB audio
// interface, with a progress line on USB serial.
// Build with: tests/build.sh tests/audio -DUSB_MIDI_AUDIO_SERIAL
#include <Arduino.h>
#include <AudioStream.h>
#include <usb_audio.h>
#include "output_i2s.h"
#include "synth_sine.h"

AudioSynthWaveformSine sine;
AudioOutputI2S i2s;
AudioOutputUSB usb;
AudioConnection c1(sine, 0, i2s, 0);
AudioConnection c2(sine, 0, i2s, 1);
AudioConnection c3(sine, 0, usb, 0);
AudioConnection c4(sine, 0, usb, 1);

int main(void)
{
    AudioMemory(12);
    sine.frequency(440);
    sine.amplitude(0.5);
    for (unsigned n = 0;; n++) {
        Serial.printf("audio %u cpu=%.1f%%\n", n, AudioProcessorUsage());
        while (usbMIDI.read()) {
            Serial.printf("midi type=%02x d1=%u d2=%u\n", usbMIDI.getType(),
                          usbMIDI.getData1(), usbMIDI.getData2());
            usbMIDI.sendNoteOn(usbMIDI.getData1(), 100, 1);
        }
        delay(500);
    }
}
