#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <unordered_map>
#include <emscripten.h>

#include "nes/nes.h"
#include "nes/params.h"
#include "nes/cartridge/parse_rom.h"
#include "nes/cartridge/mapper.h"
#include "nes/cartridge/mappers/mapper_004.h"
#include "nes/joy/controllers/standard.h"
#include "nes/ppu/ppu.h"

static NES_Params params = {
  44100, // apu_sample_rate
  100,   // speed (%)
  false, // log_cpu
  true   // ppu_timing_hack
};

static NES* nes = nullptr;
static JOY_Standard* joy1 = nullptr;
static Mapper* current_cart = nullptr;
static ROM_File* current_rom = nullptr;

// Standard 256x240 RGBA buffer
static uint8_t canvas_rgba[256 * 240 * 4];

// WideNES 768x432 (16:9 widescreen) RGBA buffer
static constexpr int WIDE_W = 768;
static constexpr int WIDE_H = 432;
static uint8_t wide_rgba[WIDE_W * WIDE_H * 4];

// --- Headless WideNES Engine (ported from ANESE's WideNESModule) ---
struct WideTile {
  int x = 0, y = 0;
  bool done[16][15] = {{false}};
  int  fill[16][15] = {{0}};
  u8 fb[256 * 240 * 4] = {0};
  u8 fb_new[256 * 240 * 4] = {0};
};

struct WideScene {
  struct ScrollData {
    int sx, sy, lx, ly;
  };
  std::unordered_map<int, ScrollData> scroll_hash;
  std::unordered_map<int, std::unordered_map<int, WideTile*>> tiles;
};

static std::unordered_map<int, WideScene> scenes;
static int scene_id = 0;
static int next_scene_id = 1;
static uint stitch_timer = 0;
static int scroll_x = 0, scroll_y = 0;
static u8 last_sx = 0, last_sy = 0;
static u8 curr_sx = 0, curr_sy = 0;
static int phash_last = 0;

static struct {
  bool ppuscroll_changed = false;
  uint ppuscroll_line = 0, ppuscroll_cycle = 0;
  bool ppuscroll_rendering = false;
  u8 new_sx = 0, new_sy = 0;

  bool ppuaddr_active = false;
  bool ppuaddr_changed = false;
  uint ppuaddr_line = 0, ppuaddr_cycle = 0;
  bool ppuaddr_rendering = false;
  uint ppuaddr_cut = 0;
  u8 addr_sy = 0;

  bool mmc3_active = false;
  uint mmc3_line = 0;
  u8 mmc3_pre_x = 0, mmc3_pre_y = 0;
} h_state;

static int pad_l = 0, pad_r = 0, pad_t = 0, pad_b = 0;

static void clear_widenes() {
  for (auto& sp : scenes) {
    for (auto& col : sp.second.tiles) {
      for (auto& row : col.second) {
        delete row.second;
      }
    }
  }
  scenes.clear();
  scene_id = 0;
  next_scene_id = 1;
  scroll_x = scroll_y = 0;
  last_sx = last_sy = curr_sx = curr_sy = 0;
  phash_last = 0;
  stitch_timer = 10;
  memset(&h_state, 0, sizeof(h_state));
  pad_l = pad_r = pad_t = pad_b = 0;
}

static int calc_hash_unique(const u8* fb) {
  uint hash = 0;
  for (int x = pad_l; x < 256 - pad_r; x++) {
    uint chash = 0;
    for (int y = pad_t; y < 240 - pad_b; y++)
      chash = (chash + (324723947 + fb[y * 256 + x] * 2)) ^ 93485734985u;
    hash = (hash + (324723947 + chash)) ^ 93485734985u;
  }
  return (int)hash;
}

static int calc_hash_percept(const u8* fb) {
  int hash = 0;
  for (int x = pad_l; x < 256 - pad_r; x++)
    for (int y = pad_t; y < 240 - pad_b; y++)
      hash += fb[y * 256 + x];
  return hash;
}

static void on_ppu_write_end(void*, u16 addr, u8 val) {
  if (!nes) return;
  const PPU& ppu = nes->_ppu();
  const PPU::Registers& reg = ppu._reg();
  if (addr == PPURegisters::PPUSCROLL) {
    h_state.ppuscroll_changed = true;
    h_state.ppuscroll_rendering = reg.ppumask.is_rendering;
    h_state.ppuscroll_line = ppu._scanline();
    h_state.ppuscroll_cycle = ppu._scancycle();
    if (reg.scroll_latch == 1) h_state.new_sx = val;
    if (reg.scroll_latch == 0) h_state.new_sy = val;
  } else if (addr == PPURegisters::PPUADDR) {
    h_state.ppuaddr_changed = true;
    h_state.ppuaddr_rendering = reg.ppumask.is_rendering;
    h_state.ppuaddr_line = ppu._scanline();
    h_state.ppuaddr_cycle = ppu._scancycle();
    if (reg.scroll_latch == 0) h_state.addr_sy = 8 * reg.t.coarse_y;
  }
}

static void on_mmc3_irq(void*, Mapper_004* mmc3, bool irq_enabled) {
  h_state.mmc3_active = true;
  h_state.mmc3_pre_x = h_state.new_sx;
  h_state.mmc3_pre_y = h_state.new_sy;
  h_state.mmc3_line = irq_enabled ? mmc3->peek_irq_latch() : 239;
}

static void on_mapper_changed(void*, Mapper* mapper) {
  clear_widenes();
  if (mapper && mapper->mapper_number() == 4) {
    static_cast<Mapper_004*>(mapper)->_did_irq_callbacks.add_cb(on_mmc3_irq, nullptr);
  }
}

static void on_ppu_frame_end(void*) {
  if (!nes) return;
  const PPU& ppu = nes->_ppu();
  const u8* bgr_fb = nullptr;
  ppu.getFramebuffBgr(&bgr_fb);
  if (!bgr_fb) return;

  pad_l = ppu._reg().ppumask.m ? 0 : 8;
  pad_r = 0;
  pad_t = 0;
  pad_b = 0;

  if (h_state.ppuscroll_changed && h_state.ppuscroll_line < 241 && h_state.ppuscroll_rendering) {
    h_state.ppuaddr_active = true;
    uint cut = h_state.ppuscroll_line + (h_state.ppuscroll_cycle > 85 ? 1 : 0);
    if (cut < 120) pad_t = cut; else pad_b = 239 - cut;
  }
  if (h_state.ppuaddr_changed && h_state.ppuaddr_line < 241 && h_state.ppuaddr_rendering) {
    h_state.ppuaddr_active = true;
    h_state.ppuaddr_cut = h_state.ppuaddr_line + (h_state.ppuaddr_cycle > 85 ? 1 : 0);
    if (h_state.ppuaddr_cut < 120) pad_t = h_state.ppuaddr_cut; else pad_b = 239 - h_state.ppuaddr_cut;
  }
  if (h_state.mmc3_active) {
    if (h_state.mmc3_line < 120) pad_t = h_state.mmc3_line;
    else pad_b = 239 - h_state.mmc3_line;
  }

  curr_sx = h_state.new_sx;
  curr_sy = h_state.ppuaddr_active ? h_state.addr_sy : h_state.new_sy;
  if (h_state.mmc3_active && h_state.mmc3_line > 120) {
    curr_sx = h_state.mmc3_pre_x;
    curr_sy = h_state.mmc3_pre_y;
  }

  int dx = (int)curr_sx - (int)last_sx;
  int dy = (int)curr_sy - (int)last_sy;
  int thresh_w = (256 - pad_l - pad_r) - 10;
  int thresh_h = (240 - pad_t - pad_b) - 10;
  if (std::abs(dx) > thresh_w) dx += (dx < 0) ? 256 : -256;
  if (std::abs(dy) > thresh_h) dy += (dy < 0) ? 240 : -240;
  if (h_state.ppuaddr_active && !h_state.mmc3_active && std::abs(dy) >= (int)h_state.ppuaddr_cut) dy = 0;

  scroll_x += dx;
  scroll_y += dy;
  last_sx = curr_sx;
  last_sy = curr_sy;

  const u8* nes_col_fb = nullptr;
  ppu.getFramebuffNESColorBgr(&nes_col_fb);
  int hash = calc_hash_unique(nes_col_fb);
  int phash = calc_hash_percept(nes_col_fb);

  if (std::abs(phash_last - phash) > 100000) {
    stitch_timer = 180;
    memset(&h_state, 0, sizeof(h_state));
    bool matched = false;
    for (auto& sp : scenes) {
      auto it = sp.second.scroll_hash.find(hash);
      if (it != sp.second.scroll_hash.end()) {
        scene_id = sp.first;
        scroll_x = it->second.sx;
        scroll_y = it->second.sy;
        last_sx = it->second.lx;
        last_sy = it->second.ly;
        matched = true;
        break;
      }
    }
    if (!matched) {
      scene_id = next_scene_id++;
      scroll_x = scroll_y = 0;
      last_sx = last_sy = 0;
    }
  } else if (stitch_timer > 0) {
    stitch_timer--;
    for (auto& sp : scenes) {
      if (sp.first == scene_id) continue;
      auto it = sp.second.scroll_hash.find(hash);
      if (it != sp.second.scroll_hash.end()) {
        for (auto& col : scenes[scene_id].tiles)
          for (auto& row : col.second) delete row.second;
        scenes.erase(scene_id);
        scene_id = sp.first;
        scroll_x = it->second.sx;
        scroll_y = it->second.sy;
        last_sx = it->second.lx;
        last_sy = it->second.ly;
        stitch_timer = 0;
        break;
      }
    }
  }

  scenes[scene_id].scroll_hash[hash] = {scroll_x, scroll_y, last_sx, last_sy};
  phash_last = phash;

  for (int sx = pad_l; sx < 256 - pad_r; sx++) {
    for (int sy = pad_t; sy < 240 - pad_b; sy++) {
      int tx = (int)std::floor((scroll_x + sx) / 256.0);
      int ty = (int)std::floor((scroll_y + sy) / 240.0);
      WideTile*& tile = scenes[scene_id].tiles[tx][ty];
      if (!tile) {
        tile = new WideTile();
        tile->x = tx;
        tile->y = ty;
      }
      uint px = (scroll_x - tx * 256) + sx;
      uint py = (scroll_y - ty * 240) + sy;
      int bx = px / 16;
      int by = py / 16;
      tile->fill[bx][by]++;
      uint si = (256 * 4 * sy) + (4 * sx);
      uint di = (256 * 4 * py) + (4 * px);
      tile->fb_new[di + 0] = bgr_fb[si + 0];
      tile->fb_new[di + 1] = bgr_fb[si + 1];
      tile->fb_new[di + 2] = bgr_fb[si + 2];
      tile->fb_new[di + 3] = 255;
    }
  }

  int base_tx = (int)std::floor(scroll_x / 256.0);
  int base_ty = (int)std::floor(scroll_y / 240.0);
  for (int ox : {0, 1}) {
    for (int oy : {0, 1}) {
      WideTile* tile = scenes[scene_id].tiles[base_tx + ox][base_ty + oy];
      if (!tile) continue;
      for (int bx = 0; bx < 16; bx++) {
        for (int by = 0; by < 15; by++) {
          if (tile->fill[bx][by] == 256) {
            tile->done[bx][by] = true;
            for (int x = 0; x < 16; x++) {
              for (int y = 0; y < 16; y++) {
                uint pi = (256 * 4 * (by * 16 + y)) + (4 * (bx * 16 + x));
                memcpy(&tile->fb[pi], &tile->fb_new[pi], 4);
              }
            }
          }
          tile->fill[bx][by] = 0;
        }
      }
    }
  }
}

extern "C" {

EMSCRIPTEN_KEEPALIVE
uint8_t* alloc_rom_buffer(int size) { return (uint8_t*)std::malloc(size); }

EMSCRIPTEN_KEEPALIVE
void free_rom_buffer(uint8_t* ptr) { std::free(ptr); }

EMSCRIPTEN_KEEPALIVE
bool load_rom(const uint8_t* data, int size) {
  if (!nes) {
    nes = new NES(params);
    joy1 = new JOY_Standard("P1");
    nes->attach_joy(0, joy1);
    nes->_callbacks.cart_changed.add_cb(on_mapper_changed, nullptr);
    nes->_ppu()._callbacks.frame_end.add_cb(on_ppu_frame_end, nullptr);
    nes->_ppu()._callbacks.write_end.add_cb(on_ppu_write_end, nullptr);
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

static float* last_audio_ptr = nullptr;
static uint last_audio_len = 0;

EMSCRIPTEN_KEEPALIVE
bool step_frame() {
  if (!nes || !nes->isRunning()) return false;
  nes->step_frame();

  // Drain audio buffer every frame just like EmuModule::output()
  nes->getAudiobuff(&last_audio_ptr, &last_audio_len);

  const u8* fb = nullptr;
  nes->getFramebuff(&fb);
  if (!fb) return false;

  for (int i = 0; i < 256 * 240; i++) {
    int idx = i * 4;
    canvas_rgba[idx + 0] = fb[idx + 2];
    canvas_rgba[idx + 1] = fb[idx + 1];
    canvas_rgba[idx + 2] = fb[idx + 0];
    canvas_rgba[idx + 3] = 255;
  }
  return nes->isRunning();
}

EMSCRIPTEN_KEEPALIVE
uint8_t* get_framebuffer() { return canvas_rgba; }

EMSCRIPTEN_KEEPALIVE
uint8_t* render_widenes_frame() {
  std::memset(wide_rgba, 0, sizeof(wide_rgba));
  const int origin_x = (WIDE_W - 256) / 2;
  const int origin_y = (WIDE_H - 240) / 2;

  // Draw stitched wideNES tiles
  for (auto& col : scenes[scene_id].tiles) {
    for (auto& row : col.second) {
      const WideTile* tile = row.second;
      if (!tile) continue;
      int dst_x0 = origin_x - (scroll_x - tile->x * 256);
      int dst_y0 = origin_y - (scroll_y - tile->y * 240);
      for (int y = 0; y < 240; y++) {
        int dy = dst_y0 + y;
        if (dy < 0 || dy >= WIDE_H) continue;
        for (int x = 0; x < 256; x++) {
          int dx = dst_x0 + x;
          if (dx < 0 || dx >= WIDE_W) continue;
          int si = (y * 256 + x) * 4;
          int di = (dy * WIDE_W + dx) * 4;
          int bx = x / 16, by = y / 16;
          const u8* src = tile->done[bx][by] ? tile->fb : tile->fb_new;
          if (src[si + 3] > 0) {
            wide_rgba[di + 0] = src[si + 2];
            wide_rgba[di + 1] = src[si + 1];
            wide_rgba[di + 2] = src[si + 0];
            wide_rgba[di + 3] = 255;
          }
        }
      }
    }
  }

  // Draw live active NES screen on top in center
  for (int y = pad_t; y < 240 - pad_b; y++) {
    int dy = origin_y + y;
    if (dy < 0 || dy >= WIDE_H) continue;
    for (int x = pad_l; x < 256 - pad_r; x++) {
      int dx = origin_x + x;
      if (dx < 0 || dx >= WIDE_W) continue;
      int si = (y * 256 + x) * 4;
      int di = (dy * WIDE_W + dx) * 4;
      wide_rgba[di + 0] = canvas_rgba[si + 0];
      wide_rgba[di + 1] = canvas_rgba[si + 1];
      wide_rgba[di + 2] = canvas_rgba[si + 2];
      wide_rgba[di + 3] = 255;
    }
  }
  return wide_rgba;
}

EMSCRIPTEN_KEEPALIVE
float* get_audio_ptr() { return last_audio_ptr; }

EMSCRIPTEN_KEEPALIVE
int get_audio_len() { return (int)last_audio_len; }

}
