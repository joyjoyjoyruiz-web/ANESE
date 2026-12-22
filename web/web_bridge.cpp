#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <emscripten.h>

#include "nes/nes.h"
#include "nes/params.h"
#include "nes/cartridge/parse_rom.h"
#include "nes/cartridge/mapper.h"
#include "nes/joy/controllers/standard.h"

static NES_Params params = {
  44100, // apu_sample_rate
  100,   // speed (%)
  false, // log_cpu
  true   // ppu_timing_hack (fogleman_nmi_hack - required for many ROMs to boot!)
};

static NES* nes = nullptr;
static JOY_Standard* joy1 = nullptr;
static Mapper* current_cart = nullptr;
static ROM_File* current_rom = nullptr;

// Output RGBA buffer formatted for HTML5 Canvas (R, G, B, A bytes)
static uint8_t canvas_rgba[256 * 240 * 4];

extern "C" {

EMSCRIPTEN_KEEPALIVE
uint8_t* alloc_rom_buffer(int size) {
  return (uint8_t*)std::malloc(size);
}

EMSCRIPTEN_KEEPALIVE
void free_rom_buffer(uint8_t* ptr) {
  std::free(ptr);
}

EMSCRIPTEN_KEEPALIVE
bool load_rom(const uint8_t* data, int size) {
  if (!nes) {
    nes = new NES(params);
    joy1 = new JOY_Standard("P1");
    nes->attach_joy(0, joy1);
  }

  nes->removeCartridge();
  delete current_cart;
  current_cart = nullptr;
  delete current_rom;
  current_rom = nullptr;

  current_rom = parseROM(data, (uint)size);
  if (!current_rom) return false;

  current_cart = Mapper::Factory(current_rom);
  if (!current_cart) {
    delete current_rom;
    current_rom = nullptr;
    return false;
  }

  if (!nes->loadCartridge(current_cart)) {
    delete current_cart;
    current_cart = nullptr;
    delete current_rom;
    current_rom = nullptr;
    return false;
  }

  nes->updated_params();
  nes->power_cycle();
  return true;
}

EMSCRIPTEN_KEEPALIVE
void set_controller(uint8_t mask) {
  if (!joy1) return;
  joy1->set_button(JOY_Standard_Button::A,      (mask & 0x01) != 0);
  joy1->set_button(JOY_Standard_Button::B,      (mask & 0x02) != 0);
  joy1->set_button(JOY_Standard_Button::Select, (mask & 0x04) != 0);
  joy1->set_button(JOY_Standard_Button::Start,  (mask & 0x08) != 0);
  joy1->set_button(JOY_Standard_Button::Up,     (mask & 0x10) != 0);
  joy1->set_button(JOY_Standard_Button::Down,   (mask & 0x20) != 0);
  joy1->set_button(JOY_Standard_Button::Left,   (mask & 0x40) != 0);
  joy1->set_button(JOY_Standard_Button::Right,  (mask & 0x80) != 0);
}

EMSCRIPTEN_KEEPALIVE
bool step_frame() {
  if (!nes || !nes->isRunning()) return false;
  nes->step_frame();

  const u8* fb = nullptr;
  nes->getFramebuff(&fb);
  if (!fb) return false;

  for (int i = 0; i < 256 * 240; i++) {
    int idx = i * 4;
    canvas_rgba[idx + 0] = fb[idx + 2]; // R
    canvas_rgba[idx + 1] = fb[idx + 1]; // G
    canvas_rgba[idx + 2] = fb[idx + 0]; // B
    canvas_rgba[idx + 3] = 255;         // A
  }
  return nes->isRunning();
}

EMSCRIPTEN_KEEPALIVE
uint8_t* get_framebuffer() {
  return canvas_rgba;
}

}
