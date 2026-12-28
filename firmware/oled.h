#pragma once
#include <Wire.h>

// Police compacte pour les états, distances et consignes affichés en ASCII.
constexpr char glyphNames[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789+-: ";
constexpr uint8_t glyphs[][5] = {
  {126,17,17,17,126},{127,73,73,73,54},{62,65,65,65,34},{127,65,65,34,28},
  {127,73,73,73,65},{127,9,9,9,1},{62,65,73,73,122},{127,8,8,8,127},
  {0,65,127,65,0},{32,64,65,63,1},{127,8,20,34,65},{127,64,64,64,64},
  {127,2,12,2,127},{127,4,8,16,127},{62,65,65,65,62},{127,9,9,9,6},
  {62,65,81,33,94},{127,9,25,41,70},{70,73,73,73,49},{1,1,127,1,1},
  {63,64,64,64,63},{31,32,64,32,31},{127,32,24,32,127},{99,20,8,20,99},
  {3,4,120,4,3},{97,81,73,69,67},
  {62,81,73,69,62},{0,66,127,64,0},{66,97,81,73,70},{33,65,69,75,49},
  {24,20,18,127,16},{39,69,69,69,57},{60,74,73,73,48},{1,113,9,5,3},
  {54,73,73,73,54},{6,73,73,41,30},{8,8,62,8,8},{8,8,8,8,8},{0,54,54,0,0},{0,0,0,0,0}
};
constexpr uint8_t OLED = 0x3c;

inline bool oledInit() {
  constexpr uint8_t setup[] = {
    0xae,0xd5,0x80,0xa8,0x3f,0xd3,0x00,0x40,0x8d,0x14,0x20,0x02,
    0xa1,0xc8,0xda,0x12,0x81,0x8f,0xd9,0xf1,0xdb,0x40,0xa4,0xa6,0xaf
  };
  Wire.beginTransmission(OLED);
  Wire.write(uint8_t(0));
  Wire.write(setup, sizeof(setup));
  return Wire.endTransmission() == 0;
}

inline void oledLine(uint8_t row, const char* text) {
  uint8_t columns[128]{};
  for (int index = 0; index < 21 && text[index]; ++index) {
    const char* glyph = strchr(glyphNames, text[index]);
    if (glyph) {
      memcpy(columns + index * 6, glyphs[glyph - glyphNames], 5);
    }
  }
  Wire.beginTransmission(OLED);
  Wire.write(uint8_t(0));
  Wire.write(uint8_t(0xb0 | row));
  Wire.write(uint8_t(0));
  Wire.write(uint8_t(0x10));
  if (Wire.endTransmission() != 0) return;
  for (size_t offset = 0; offset < sizeof(columns); offset += 16) {
    Wire.beginTransmission(OLED);
    Wire.write(uint8_t(0x40));
    Wire.write(columns + offset, 16);
    if (Wire.endTransmission() != 0) return;
  }
}
