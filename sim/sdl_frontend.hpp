//============================================================================
//  Tandy 2000 / Tandy 2000HD - Real-Time SDL2 Video / Audio / Input Frontend
//  Cross-platform: Linux, macOS (Homebrew SDL2), Windows (MSYS2 UCRT64 SDL2)
//============================================================================
#pragma once

#ifdef USE_SDL2

#ifndef SDL_MAIN_HANDLED
#define SDL_MAIN_HANDLED
#endif
#include <SDL.h>

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <iostream>
#include <string>
#include <vector>

#ifdef USE_IMGUI
#include "imgui_overlay.hpp"
#endif

namespace tandy2k_sdl {

struct KeyEvent {
    uint16_t code9;  // bit 8 = extended (0xE0), bits 7:0 = PS/2 Set 2 scancode
    bool pressed;
};

struct MousePacket {
    int8_t dx;
    int8_t dy;       // PS/2 convention: up is positive
    bool btn_l;
    bool btn_r;
    bool btn_m;
};

// Map SDL_Scancode -> 9-bit {ext, PS/2 Set 2 scancode} matching rtl/tandy2k_kbd.sv
inline uint16_t sdl_to_ps2_set2(SDL_Scancode sc) {
    switch (sc) {
        // Number row
        case SDL_SCANCODE_1:            return 0x016;
        case SDL_SCANCODE_2:            return 0x01E;
        case SDL_SCANCODE_3:            return 0x026;
        case SDL_SCANCODE_4:            return 0x025;
        case SDL_SCANCODE_5:            return 0x02E;
        case SDL_SCANCODE_6:            return 0x036;
        case SDL_SCANCODE_7:            return 0x03D;
        case SDL_SCANCODE_8:            return 0x03E;
        case SDL_SCANCODE_9:            return 0x046;
        case SDL_SCANCODE_0:            return 0x045;
        case SDL_SCANCODE_MINUS:        return 0x04E;
        case SDL_SCANCODE_EQUALS:       return 0x055;
        case SDL_SCANCODE_BACKSPACE:    return 0x066;
        case SDL_SCANCODE_BACKSLASH:    return 0x05D;
        case SDL_SCANCODE_GRAVE:        return 0x00E;
        case SDL_SCANCODE_PAUSE:        return 0x177;
        case SDL_SCANCODE_PRINTSCREEN:  return 0x17C;

        // Function & control keys (F1-F12 passed natively to Tandy 2000)
        case SDL_SCANCODE_ESCAPE:       return 0x076;
        case SDL_SCANCODE_F1:           return 0x005;
        case SDL_SCANCODE_F2:           return 0x006;
        case SDL_SCANCODE_F3:           return 0x004;
        case SDL_SCANCODE_F4:           return 0x00C;
        case SDL_SCANCODE_F5:           return 0x003;
        case SDL_SCANCODE_F6:           return 0x00B;
        case SDL_SCANCODE_F7:           return 0x083;
        case SDL_SCANCODE_F8:           return 0x00A;
        case SDL_SCANCODE_F9:           return 0x001;
        case SDL_SCANCODE_F10:          return 0x009;
        case SDL_SCANCODE_F11:          return 0x078;
        case SDL_SCANCODE_F12:          return 0x007;
        case SDL_SCANCODE_SCROLLLOCK:   return 0x07E; // Tandy 2000 HOLD key
        case SDL_SCANCODE_NUMLOCKCLEAR: return 0x077;

        // Top letter row
        case SDL_SCANCODE_TAB:          return 0x00D;
        case SDL_SCANCODE_Q:            return 0x015;
        case SDL_SCANCODE_W:            return 0x01D;
        case SDL_SCANCODE_E:            return 0x024;
        case SDL_SCANCODE_R:            return 0x02D;
        case SDL_SCANCODE_T:            return 0x02C;
        case SDL_SCANCODE_Y:            return 0x035;
        case SDL_SCANCODE_U:            return 0x03C;
        case SDL_SCANCODE_I:            return 0x043;
        case SDL_SCANCODE_O:            return 0x044;
        case SDL_SCANCODE_P:            return 0x04D;
        case SDL_SCANCODE_LEFTBRACKET:  return 0x054;
        case SDL_SCANCODE_RIGHTBRACKET: return 0x05B;

        // Home row
        case SDL_SCANCODE_CAPSLOCK:     return 0x058;
        case SDL_SCANCODE_LCTRL:        return 0x014;
        case SDL_SCANCODE_RCTRL:        return 0x114;
        case SDL_SCANCODE_A:            return 0x01C;
        case SDL_SCANCODE_S:            return 0x01B;
        case SDL_SCANCODE_D:            return 0x023;
        case SDL_SCANCODE_F:            return 0x02B;
        case SDL_SCANCODE_G:            return 0x034;
        case SDL_SCANCODE_H:            return 0x033;
        case SDL_SCANCODE_J:            return 0x03B;
        case SDL_SCANCODE_K:            return 0x042;
        case SDL_SCANCODE_L:            return 0x04B;
        case SDL_SCANCODE_SEMICOLON:    return 0x04C;
        case SDL_SCANCODE_APOSTROPHE:   return 0x052;
        case SDL_SCANCODE_RETURN:       return 0x05A;

        // Bottom row
        case SDL_SCANCODE_LALT:         return 0x011;
        case SDL_SCANCODE_RALT:         return 0x111;
        case SDL_SCANCODE_LSHIFT:       return 0x012;
        case SDL_SCANCODE_RSHIFT:       return 0x059;
        case SDL_SCANCODE_Z:            return 0x01A;
        case SDL_SCANCODE_X:            return 0x022;
        case SDL_SCANCODE_C:            return 0x021;
        case SDL_SCANCODE_V:            return 0x02A;
        case SDL_SCANCODE_B:            return 0x032;
        case SDL_SCANCODE_N:            return 0x031;
        case SDL_SCANCODE_M:            return 0x03A;
        case SDL_SCANCODE_COMMA:        return 0x041;
        case SDL_SCANCODE_PERIOD:       return 0x049;
        case SDL_SCANCODE_SLASH:        return 0x04A;
        case SDL_SCANCODE_SPACE:        return 0x029;

        // Cursor & navigation keys (extended PS/2 Set 2)
        case SDL_SCANCODE_INSERT:       return 0x170;
        case SDL_SCANCODE_DELETE:       return 0x171;
        case SDL_SCANCODE_HOME:         return 0x16C;
        case SDL_SCANCODE_END:          return 0x169;
        case SDL_SCANCODE_PAGEUP:       return 0x17D;
        case SDL_SCANCODE_PAGEDOWN:     return 0x17A;
        case SDL_SCANCODE_UP:           return 0x175;
        case SDL_SCANCODE_DOWN:         return 0x172;
        case SDL_SCANCODE_LEFT:         return 0x16B;
        case SDL_SCANCODE_RIGHT:        return 0x174;

        // Numeric keypad
        case SDL_SCANCODE_KP_0:         return 0x070;
        case SDL_SCANCODE_KP_1:         return 0x069;
        case SDL_SCANCODE_KP_2:         return 0x072;
        case SDL_SCANCODE_KP_3:         return 0x07A;
        case SDL_SCANCODE_KP_4:         return 0x06B;
        case SDL_SCANCODE_KP_5:         return 0x073;
        case SDL_SCANCODE_KP_6:         return 0x074;
        case SDL_SCANCODE_KP_7:         return 0x06C;
        case SDL_SCANCODE_KP_8:         return 0x075;
        case SDL_SCANCODE_KP_9:         return 0x07D;
        case SDL_SCANCODE_KP_MINUS:     return 0x07B;
        case SDL_SCANCODE_KP_PLUS:      return 0x079;
        case SDL_SCANCODE_KP_PERIOD:    return 0x071;
        case SDL_SCANCODE_KP_MULTIPLY:  return 0x07C;
        case SDL_SCANCODE_KP_DIVIDE:    return 0x14A;
        case SDL_SCANCODE_KP_ENTER:     return 0x15A;

        default:                        return 0x000;
    }
}

class SdlFrontend {
public:
    static constexpr uint64_t CLK_SYS_HZ = 56000000ULL;
    static constexpr int TEX_MAX_W = 800;
    static constexpr int TEX_MAX_H = 400;

    bool quit_requested = false;
    bool reset_requested = false;
    bool screenshot_requested = false;
    bool swap_floppies_requested = false;
    bool pause_toggle_requested = false;
    bool overlay_toggle_requested = false;
    bool audio_muted = false;

    void inject_ps2_key(uint16_t code9, bool pressed) {
        key_queue_.push_back({code9, pressed});
    }

    bool is_fullscreen() const { return fullscreen_; }
    bool is_mouse_grabbed() const { return mouse_grabbed_; }
    bool has_audio() const { return audio_dev_ != 0; }
    int  audio_rate() const { return audio_rate_; }
    double last_fps() const { return last_fps_; }
    double last_mhz() const { return last_mhz_; }

    void set_fullscreen(bool fs) {
        fullscreen_ = fs;
        if (window_) {
            SDL_SetWindowFullscreen(window_, fullscreen_ ? SDL_WINDOW_FULLSCREEN_DESKTOP : 0);
        }
    }

    ~SdlFrontend() { shutdown(); }

    bool init(int init_w, int init_h, int scale, bool enable_audio, int audio_rate, bool grab_mouse,
              bool enable_imgui = true) {
        audio_rate_ = (audio_rate > 0) ? audio_rate : 48000;
        if (scale < 1) scale = 1;
        if (init_w < 320) init_w = 960;
        if (init_h < 240) init_h = 720;

        SDL_SetMainReady();
        Uint32 flags = SDL_INIT_VIDEO | SDL_INIT_EVENTS;
        if (enable_audio) flags |= SDL_INIT_AUDIO;

        if (SDL_Init(flags) != 0) {
            std::cerr << "Error: SDL_Init failed: " << SDL_GetError() << "\n";
            return false;
        }
        sdl_initialized_ = true;

        SDL_SetHint(SDL_HINT_RENDER_SCALE_QUALITY, "0"); // Crisp nearest-neighbor scaling

        window_ = SDL_CreateWindow(
            "Tandy 2000 / 2000HD (Verilator SDL2)",
            SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
            init_w * scale, init_h * scale,
            SDL_WINDOW_RESIZABLE | SDL_WINDOW_ALLOW_HIGHDPI
        );
        if (!window_) {
            std::cerr << "Error: SDL_CreateWindow failed: " << SDL_GetError() << "\n";
            shutdown();
            return false;
        }

        renderer_ = SDL_CreateRenderer(window_, -1, SDL_RENDERER_ACCELERATED);
        if (!renderer_) {
            renderer_ = SDL_CreateRenderer(window_, -1, SDL_RENDERER_SOFTWARE);
        }
        if (!renderer_) {
            std::cerr << "Error: SDL_CreateRenderer failed: " << SDL_GetError() << "\n";
            shutdown();
            return false;
        }

        texture_ = SDL_CreateTexture(
            renderer_,
            SDL_PIXELFORMAT_RGB24,
            SDL_TEXTUREACCESS_STREAMING,
            TEX_MAX_W, TEX_MAX_H
        );
        if (!texture_) {
            std::cerr << "Error: SDL_CreateTexture failed: " << SDL_GetError() << "\n";
            shutdown();
            return false;
        }

        scratch_rgb_.resize(static_cast<size_t>(TEX_MAX_W) * TEX_MAX_H * 3);

#ifdef USE_IMGUI
        if (enable_imgui) {
            if (!imgui_.init(window_, renderer_)) {
                std::cerr << "Warning: ImGui initialization failed; continuing without UI overlay.\n";
            } else {
                imgui_enabled_ = true;
            }
        }
#else
        (void)enable_imgui;
#endif

        if (enable_audio) {
            SDL_AudioSpec want{};
            want.freq = audio_rate_;
            want.format = AUDIO_S16SYS;
            want.channels = 2;
            want.samples = 1024;
            want.callback = nullptr; // Push via SDL_QueueAudio
            SDL_AudioSpec have{};
            audio_dev_ = SDL_OpenAudioDevice(nullptr, 0, &want, &have, 0);
            if (audio_dev_ == 0) {
                std::cerr << "Warning: SDL_OpenAudioDevice failed (" << SDL_GetError()
                          << "); continuing without audio.\n";
            } else {
                audio_rate_ = have.freq;
                SDL_PauseAudioDevice(audio_dev_, 0);
            }
        }

        set_mouse_grab(grab_mouse);
        last_title_ms_ = SDL_GetTicks();
        last_present_ms_ = last_title_ms_;
        audio_batch_.reserve(1024);
        return true;
    }

    void shutdown() {
#ifdef USE_IMGUI
        imgui_.shutdown();
        imgui_enabled_ = false;
#endif
        if (audio_dev_ != 0) {
            SDL_CloseAudioDevice(audio_dev_);
            audio_dev_ = 0;
        }
        if (texture_) {
            SDL_DestroyTexture(texture_);
            texture_ = nullptr;
        }
        if (renderer_) {
            SDL_DestroyRenderer(renderer_);
            renderer_ = nullptr;
        }
        if (window_) {
            SDL_DestroyWindow(window_);
            window_ = nullptr;
        }
        if (sdl_initialized_) {
            SDL_Quit();
            sdl_initialized_ = false;
        }
    }

    // Called every clk_sys tick (56.000 MHz) to decimate stereo 16-bit PCM
    inline void push_audio_tick(int16_t left, int16_t right) {
        if (audio_dev_ == 0) return;
        audio_sum_l_ += left;
        audio_sum_r_ += right;
        audio_sum_n_++;
        audio_phase_ += static_cast<uint64_t>(audio_rate_);
        if (audio_phase_ >= CLK_SYS_HZ) {
            audio_phase_ -= CLK_SYS_HZ;
            int16_t s_l = 0, s_r = 0;
            if (!audio_muted && audio_sum_n_ > 0) {
                s_l = static_cast<int16_t>(audio_sum_l_ / audio_sum_n_);
                s_r = static_cast<int16_t>(audio_sum_r_ / audio_sum_n_);
            }
            audio_sum_l_ = 0;
            audio_sum_r_ = 0;
            audio_sum_n_ = 0;

            audio_batch_.push_back(s_l);
            audio_batch_.push_back(s_r);
            if (audio_batch_.size() >= 1024) {
                flush_audio();
            }
        }
    }

    void flush_audio() {
        if (audio_dev_ == 0 || audio_batch_.empty()) return;
        const Uint32 bytes_per_sec = static_cast<Uint32>(audio_rate_) * 4U;
        const Uint32 max_queued = bytes_per_sec / 5U; // Cap latency at ~200 ms
        if (SDL_GetQueuedAudioSize(audio_dev_) > max_queued) {
            SDL_ClearQueuedAudio(audio_dev_);
        }
        SDL_QueueAudio(audio_dev_, audio_batch_.data(),
                       static_cast<Uint32>(audio_batch_.size() * sizeof(int16_t)));
        audio_batch_.clear();
    }

#ifdef USE_IMGUI
    void present_frame(const std::vector<uint8_t> &rgb, int buf_stride_w, int src_w, int src_h,
                       bool completed_frame, int monitor_mode, bool aspect_4_3, bool scanlines,
                       tandy2k_imgui::UiState *ui = nullptr) {
#else
    void present_frame(const std::vector<uint8_t> &rgb, int buf_stride_w, int src_w, int src_h,
                       bool completed_frame, int monitor_mode, bool aspect_4_3, bool scanlines) {
#endif
        if (!renderer_ || !texture_) return;
        if (completed_frame) frames_since_title_++;

        src_w = std::max(1, std::min(src_w, TEX_MAX_W));
        src_h = std::max(1, std::min(src_h, TEX_MAX_H));

        const uint8_t *upload_ptr = rgb.data();
        int upload_pitch = buf_stride_w * 3;
        if (monitor_mode != 0) {
            const size_t n_px = static_cast<size_t>(TEX_MAX_W) * TEX_MAX_H;
            if (scratch_rgb_.size() < n_px * 3) scratch_rgb_.resize(n_px * 3);
            for (int y = 0; y < src_h; ++y) {
                const uint8_t *srow = rgb.data() + static_cast<size_t>(y) * buf_stride_w * 3;
                uint8_t *drow = scratch_rgb_.data() + static_cast<size_t>(y) * TEX_MAX_W * 3;
                for (int x = 0; x < src_w; ++x) {
                    const uint32_t r = srow[x * 3 + 0];
                    const uint32_t g = srow[x * 3 + 1];
                    const uint32_t b = srow[x * 3 + 2];
                    const uint32_t luma = (r * 77U + g * 150U + b * 29U) >> 8;
                    if (monitor_mode == 1) {
                        // VM-1 Green phosphor monochrome
                        drow[x * 3 + 0] = static_cast<uint8_t>((luma * 20U) / 255U);
                        drow[x * 3 + 1] = static_cast<uint8_t>(luma);
                        drow[x * 3 + 2] = static_cast<uint8_t>((luma * 40U) / 255U);
                    } else {
                        // Amber phosphor monochrome
                        drow[x * 3 + 0] = static_cast<uint8_t>(luma);
                        drow[x * 3 + 1] = static_cast<uint8_t>((luma * 176U) / 255U);
                        drow[x * 3 + 2] = static_cast<uint8_t>((luma * 16U) / 255U);
                    }
                }
            }
            upload_ptr = scratch_rgb_.data();
            upload_pitch = TEX_MAX_W * 3;
        }
        SDL_Rect src_rect{0, 0, src_w, src_h};
        SDL_UpdateTexture(texture_, &src_rect, upload_ptr, upload_pitch);

        int out_w = src_w, out_h = src_h;
        SDL_GetRendererOutputSize(renderer_, &out_w, &out_h);
        int win_w = out_w, win_h = out_h;
        if (window_) SDL_GetWindowSize(window_, &win_w, &win_h);
        int top_px = 0;
#ifdef USE_IMGUI
        if (imgui_enabled_ && ui && ui->overlay_visible && win_h > 0) {
            top_px = (imgui_.top_bar_height() * out_h) / win_h;
        }
#endif
        const int avail_h = std::max(1, out_h - top_px);
        double target_ar = aspect_4_3 ? (4.0 / 3.0)
                                      : (static_cast<double>(src_w) / static_cast<double>(src_h));
        int dst_w = out_w;
        int dst_h = static_cast<int>(static_cast<double>(dst_w) / target_ar + 0.5);
        if (dst_h > avail_h) {
            dst_h = avail_h;
            dst_w = static_cast<int>(static_cast<double>(dst_h) * target_ar + 0.5);
        }
        dst_w = std::max(1, dst_w);
        dst_h = std::max(1, dst_h);
        SDL_Rect dst{(out_w - dst_w) / 2, top_px + (avail_h - dst_h) / 2, dst_w, dst_h};

        SDL_RenderSetScale(renderer_, 1.0f, 1.0f);
        SDL_RenderSetViewport(renderer_, nullptr);
        SDL_RenderSetClipRect(renderer_, nullptr);
        SDL_SetRenderDrawColor(renderer_, 0, 0, 0, 255);
        SDL_RenderClear(renderer_);
        SDL_RenderCopy(renderer_, texture_, &src_rect, &dst);

        if (scanlines && dst_h >= src_h) {
            SDL_SetRenderDrawBlendMode(renderer_, SDL_BLENDMODE_BLEND);
            SDL_SetRenderDrawColor(renderer_, 0, 0, 0, 72);
            const int step = std::max(2, dst_h / src_h);
            for (int y = dst.y + step - 1; y < dst.y + dst.h; y += step) {
                SDL_RenderDrawLine(renderer_, dst.x, y, dst.x + dst.w - 1, y);
            }
            SDL_SetRenderDrawBlendMode(renderer_, SDL_BLENDMODE_NONE);
        }

#ifdef USE_IMGUI
        if (imgui_enabled_ && ui) {
            imgui_.render(*ui);
        }
#endif
        SDL_RenderPresent(renderer_);
        last_present_ms_ = SDL_GetTicks();
    }

    bool should_present_periodic(uint32_t interval_ms = 50) const {
        return (SDL_GetTicks() - last_present_ms_) >= interval_ms;
    }

    bool consume_ui_dirty() {
        bool d = ui_dirty_;
        ui_dirty_ = false;
        return d;
    }

    void poll_events() {
        SDL_Event ev;
        while (SDL_PollEvent(&ev)) {
#ifdef USE_IMGUI
            const bool is_mouse_ev =
                (ev.type == SDL_MOUSEBUTTONDOWN || ev.type == SDL_MOUSEBUTTONUP ||
                 ev.type == SDL_MOUSEMOTION || ev.type == SDL_MOUSEWHEEL);
            bool handled_by_grab_click = false;
            if (imgui_enabled_) {
                if (ev.type == SDL_MOUSEBUTTONDOWN && !mouse_grabbed_) {
                    const bool ui_hit = imgui_.captures_mouse_at(ev.button.x, ev.button.y);
                    if (!ui_hit && ev.button.button == SDL_BUTTON_LEFT) {
                        set_mouse_grab(true);
                        handled_by_grab_click = true;
                        ui_dirty_ = true;
                    } else {
                        imgui_.process_event(ev);
                        ui_dirty_ = true;
                    }
                } else if (is_mouse_ev) {
                    if (!mouse_grabbed_) {
                        imgui_.process_event(ev);
                        if (ev.type == SDL_MOUSEBUTTONUP || ev.type == SDL_MOUSEWHEEL) {
                            ui_dirty_ = true;
                        }
                    }
                } else if (ev.type == SDL_WINDOWEVENT) {
                    imgui_.process_event(ev);
                    ui_dirty_ = true;
                } else if (!mouse_grabbed_) {
                    imgui_.process_event(ev);
                    if (imgui_.want_capture_keyboard()) {
                        ui_dirty_ = true;
                    }
                }
            }
            const bool ui_want_kbd = imgui_enabled_ && !mouse_grabbed_ && imgui_.want_capture_keyboard();
#else
            const bool handled_by_grab_click = false;
            const bool ui_want_kbd = false;
#endif
            switch (ev.type) {
                case SDL_QUIT:
                    quit_requested = true;
                    break;

                case SDL_KEYDOWN:
                case SDL_KEYUP: {
                    const bool pressed = (ev.type == SDL_KEYDOWN);
                    const SDL_Scancode sc = ev.key.keysym.scancode;
                    const SDL_Keymod mod = static_cast<SDL_Keymod>(ev.key.keysym.mod);
                    const bool ctrl_shift = ((mod & KMOD_CTRL) != 0) && ((mod & KMOD_SHIFT) != 0);

                    // Release mouse grab on Right Ctrl or toggle on Ctrl+Shift+G
                    if (pressed && !ev.key.repeat &&
                        ((mouse_grabbed_ && sc == SDL_SCANCODE_RCTRL) ||
                         (ctrl_shift && sc == SDL_SCANCODE_G))) {
                        set_mouse_grab(!mouse_grabbed_);
                        ui_dirty_ = true;
                        break;
                    }
                    // Simulator hotkeys (Ctrl+Shift+<key>) so all Tandy 2000 keys including F1-F12 pass through
                    if (pressed && !ev.key.repeat && ctrl_shift) {
                        if (sc == SDL_SCANCODE_F) {
                            set_fullscreen(!fullscreen_);
                            break;
                        } else if (sc == SDL_SCANCODE_M) {
                            audio_muted = !audio_muted;
                            break;
                        } else if (sc == SDL_SCANCODE_O) {
                            overlay_toggle_requested = true;
                            break;
                        } else if (sc == SDL_SCANCODE_P) {
                            pause_toggle_requested = true;
                            break;
                        } else if (sc == SDL_SCANCODE_R) {
                            reset_requested = true;
                            break;
                        } else if (sc == SDL_SCANCODE_S) {
                            screenshot_requested = true;
                            break;
                        } else if (sc == SDL_SCANCODE_X) {
                            swap_floppies_requested = true;
                            break;
                        } else if (sc == SDL_SCANCODE_Q) {
                            quit_requested = true;
                            break;
                        }
                    }

                    if (ui_want_kbd) break;
                    if (ev.key.repeat) break;

                    uint16_t ps2 = sdl_to_ps2_set2(sc);
                    if (ps2 != 0) {
                        key_queue_.push_back({ps2, pressed});
                    }
                    break;
                }

                case SDL_MOUSEBUTTONDOWN:
                case SDL_MOUSEBUTTONUP: {
                    if (handled_by_grab_click) break;
                    const bool pressed = (ev.type == SDL_MOUSEBUTTONDOWN);
                    if (!mouse_grabbed_) {
#ifdef USE_IMGUI
                        if (!imgui_enabled_ && pressed && ev.button.button == SDL_BUTTON_LEFT) {
                            set_mouse_grab(true);
                        }
#else
                        if (pressed && ev.button.button == SDL_BUTTON_LEFT) {
                            set_mouse_grab(true);
                        }
#endif
                        break;
                    }
                    bool changed = false;
                    if (ev.button.button == SDL_BUTTON_LEFT) {
                        mouse_btn_l_ = pressed;
                        changed = true;
                    } else if (ev.button.button == SDL_BUTTON_RIGHT) {
                        mouse_btn_r_ = pressed;
                        changed = true;
                    } else if (ev.button.button == SDL_BUTTON_MIDDLE) {
                        mouse_btn_m_ = pressed;
                        changed = true;
                    }
                    if (changed) {
                        mouse_btn_dirty_ = true;
                    }
                    break;
                }

                case SDL_MOUSEMOTION: {
                    if (mouse_grabbed_) {
                        mouse_acc_dx_ += ev.motion.xrel;
                        // SDL2 yrel is down-positive; PS/2 dy is up-positive
                        mouse_acc_dy_ -= ev.motion.yrel;
                    }
                    break;
                }

                case SDL_WINDOWEVENT:
                    if (ev.window.event == SDL_WINDOWEVENT_FOCUS_LOST && mouse_grabbed_) {
                        set_mouse_grab(false);
                        ui_dirty_ = true;
                    }
                    break;

                default:
                    break;
            }
        }

        // Split accumulated mouse deltas or button transitions into PS/2 packets
        while (mouse_acc_dx_ != 0 || mouse_acc_dy_ != 0 || mouse_btn_dirty_) {
            int dx = std::max(-127, std::min(127, mouse_acc_dx_));
            int dy = std::max(-127, std::min(127, mouse_acc_dy_));
            mouse_acc_dx_ -= dx;
            mouse_acc_dy_ -= dy;
            mouse_btn_dirty_ = false;
            mouse_queue_.push_back({static_cast<int8_t>(dx), static_cast<int8_t>(dy), mouse_btn_l_, mouse_btn_r_, mouse_btn_m_});
        }
    }

    // Pop next pending keyboard event into MiSTer ps2_key[10:0]
    bool pop_ps2_key(uint16_t &ps2_key_reg) {
        if (key_queue_.empty()) return false;
        KeyEvent ev = key_queue_.front();
        key_queue_.pop_front();
        ps2_key_reg = static_cast<uint16_t>(((ps2_key_reg ^ 0x0400U) & 0x0400U) |
                                            ((ev.pressed ? 1U : 0U) << 9) |
                                            (ev.code9 & 0x1FFU));
        return true;
    }

    // Pop next pending mouse packet into MiSTer ps2_mouse[24:0]
    // Matches rtl/tandy2k_clkmouse.sv: [24]=strobe, [23:16]=dy, [15:8]=dx, [5]=sy, [4]=sx, [2:0]=btn (L,R,M)
    bool pop_ps2_mouse(uint32_t &ps2_mouse_reg) {
        if (mouse_queue_.empty()) return false;
        MousePacket pkt = mouse_queue_.front();
        mouse_queue_.pop_front();
        mouse_toggle_ ^= 1U;
        uint32_t btns = (pkt.btn_l ? 1U : 0U) | (pkt.btn_r ? 2U : 0U) | (pkt.btn_m ? 4U : 0U);
        uint32_t dx_u = static_cast<uint8_t>(pkt.dx);
        uint32_t dy_u = static_cast<uint8_t>(pkt.dy);
        uint32_t sx   = (pkt.dx < 0) ? 1U : 0U;
        uint32_t sy   = (pkt.dy < 0) ? 1U : 0U;
        ps2_mouse_reg = (mouse_toggle_ << 24) |
                        (dy_u << 16) |
                        (dx_u << 8) |
                        (sy << 5) |
                        (sx << 4) |
                        btns;
        return true;
    }

    void update_title_if_due(uint64_t total_cycles, int video_w, int video_h,
                             bool fdd0, bool fdd1, bool hd) {
        if (!window_) return;
        uint32_t now = SDL_GetTicks();
        uint32_t dt = now - last_title_ms_;
        if (dt < 500) return;

        double sec = static_cast<double>(dt) / 1000.0;
        double fps = static_cast<double>(frames_since_title_) / sec;
        double mhz = static_cast<double>(total_cycles - last_title_cycles_) / (sec * 1e6);
        last_fps_ = fps;
        last_mhz_ = mhz;

        char title[256];
        std::snprintf(
            title, sizeof(title),
            "Tandy 2000 | %dx%d | %.1f FPS | %.2f MHz | FD:%c%c HD:%c | %s | %s",
            video_w, video_h, fps, mhz,
            fdd0 ? 'A' : '-', fdd1 ? 'B' : '-', hd ? 'C' : '-',
            (audio_dev_ == 0) ? "NoAudio" : (audio_muted ? "Muted" : "Audio"),
            mouse_grabbed_ ? "Mouse GRABBED (RCtrl=release)" : "Click=Mouse"
        );
        SDL_SetWindowTitle(window_, title);
        last_title_ms_ = now;
        last_title_cycles_ = total_cycles;
        frames_since_title_ = 0;
    }

private:
    void set_mouse_grab(bool grab) {
        mouse_grabbed_ = grab;
        if (window_) {
            SDL_SetRelativeMouseMode(grab ? SDL_TRUE : SDL_FALSE);
            SDL_SetWindowGrab(window_, grab ? SDL_TRUE : SDL_FALSE);
        }
#ifdef USE_IMGUI
        if (grab && imgui_enabled_) {
            imgui_.clear_mouse_input();
        }
#endif
        if (!grab && (mouse_btn_l_ || mouse_btn_r_ || mouse_btn_m_)) {
            mouse_btn_l_ = false;
            mouse_btn_r_ = false;
            mouse_btn_m_ = false;
            mouse_btn_dirty_ = true;
        }
    }

    bool sdl_initialized_ = false;
    SDL_Window *window_ = nullptr;
    SDL_Renderer *renderer_ = nullptr;
    SDL_Texture *texture_ = nullptr;
    SDL_AudioDeviceID audio_dev_ = 0;
#ifdef USE_IMGUI
    tandy2k_imgui::ImGuiOverlay imgui_;
    bool imgui_enabled_ = false;
#endif

    int audio_rate_ = 48000;
    bool fullscreen_ = false;
    bool mouse_grabbed_ = false;
    bool ui_dirty_ = false;
    std::vector<uint8_t> scratch_rgb_;

    uint64_t audio_phase_ = 0;
    int64_t audio_sum_l_ = 0;
    int64_t audio_sum_r_ = 0;
    int64_t audio_sum_n_ = 0;
    std::vector<int16_t> audio_batch_;

    std::deque<KeyEvent> key_queue_;
    std::deque<MousePacket> mouse_queue_;
    uint32_t mouse_toggle_ = 0;
    int mouse_acc_dx_ = 0;
    int mouse_acc_dy_ = 0;
    bool mouse_btn_l_ = false;
    bool mouse_btn_r_ = false;
    bool mouse_btn_m_ = false;
    bool mouse_btn_dirty_ = false;

    uint32_t last_title_ms_ = 0;
    uint32_t last_present_ms_ = 0;
    uint64_t last_title_cycles_ = 0;
    int frames_since_title_ = 0;
    double last_fps_ = 0.0;
    double last_mhz_ = 0.0;
};

} // namespace tandy2k_sdl

#endif // USE_SDL2
