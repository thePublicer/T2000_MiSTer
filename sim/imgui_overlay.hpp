//============================================================================
//  Tandy 2000 / Tandy 2000HD - Dear ImGui Overlay for Vtandy2k_sim
//  Uses SDL_Renderer2 backend (zero OpenGL/Metal/D3D dependencies).
//  Cross-platform: Linux, macOS (Apple Silicon & Intel), Windows MSYS2 UCRT64.
//============================================================================
#pragma once

#if defined(USE_SDL2) && defined(USE_IMGUI)

#include <SDL.h>
#include "imgui.h"
#include "imgui_impl_sdl2.h"
#include "imgui_impl_sdlrenderer2.h"

#include <algorithm>
#include <cfloat>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <string>
#include <vector>

namespace tandy2k_imgui {

// Hard disk sizes the core knows, by exact image size (see Readme.md)
struct HdSize {
    const char *label;
    const char *file;
    int cyls, heads;
    size_t bytes() const { return static_cast<size_t>(cyls) * static_cast<size_t>(heads) * 17U * 512U; }
};
static constexpr HdSize kHdSizes[] = {
    {"5 MB (306 cylinders, 2 heads)", "hd5m.img", 306, 2},
    {"10 MB (306 cylinders, 4 heads)", "hd10m.img", 306, 4},
    {"15 MB (306 cylinders, 6 heads)", "hd15m.img", 306, 6},
    {"20 MB (615 cylinders, 4 heads)", "hd20m.img", 615, 4},
    {"30 MB (615 cylinders, 6 heads)", "hd30m.img", 615, 6},
};

// What the log window shows. sim_main adds to it as the machine runs; the oldest entries go first
struct LogBuffer {
    static constexpr size_t kMaxIo = 20000, kMaxSerial = 5000;

    struct Io {
        uint64_t cycle;
        uint16_t port, data;
        bool write, word;
        uint32_t times;             // The same access in a row, as when software polls a status
    };
    struct Serial {                 // Up to 16 bytes in a row in one direction
        uint64_t cycle;
        bool sent;
        std::string bytes;
    };
    std::deque<Io> io;
    std::deque<Serial> serial;
    bool show_all = false, show_fdc = true, show_hdc = true, show_vpac = false;
    bool recording = false;         // I/O is recorded only while the window is open

    static bool is_fdc(uint16_t p)  { return p == 0x0004 || (p >= 0x0030 && p <= 0x0033) || p == 0x0080; }
    static bool is_hdc(uint16_t p)  { return p == 0x026C || (p >= 0x0270 && p <= 0x027F); }
    static bool is_vpac(uint16_t p) { return p >= 0x0100 && p <= 0x01AF; }

    void add(uint64_t cycle, uint16_t port, uint16_t data, bool write, bool word) {
        if (port == 0x0010) {       // 8251A data register
            if (serial.empty() || serial.back().sent != write || serial.back().bytes.size() >= 16) {
                if (serial.size() >= kMaxSerial) serial.pop_front();
                serial.push_back({cycle, write, {}});
            }
            serial.back().bytes.push_back(static_cast<char>(data & 0xFF));
        }
        if (recording && (show_all || (show_fdc && is_fdc(port)) || (show_hdc && is_hdc(port)) ||
                          (show_vpac && is_vpac(port)))) {
            if (!io.empty()) {
                Io &e = io.back();
                if (e.port == port && e.data == data && e.write == write && e.word == word) {
                    e.times++;
                    return;
                }
            }
            if (io.size() >= kMaxIo) io.pop_front();
            io.push_back({cycle, port, data, write, word, 1});
        }
    }

    static std::string text(const Io &e) {
        char buf[96];
        std::snprintf(buf, sizeof(buf), e.word ? "%12.3f ms  %s %04X = %04X  %s" : "%12.3f ms  %s %04X =   %02X  %s",
                      static_cast<double>(e.cycle) / 56000.0, e.write ? "WR" : "RD", e.port, e.data,
                      is_fdc(e.port) ? "Floppy" : is_hdc(e.port) ? "Hard disk" : is_vpac(e.port) ? "Video" : "");
        return e.times > 1 ? std::string(buf) + "  x " + std::to_string(e.times) : std::string(buf);
    }
    static std::string text(const Serial &e) {
        char buf[32];
        std::snprintf(buf, sizeof(buf), "%12.3f ms  %s ", static_cast<double>(e.cycle) / 56000.0, e.sent ? "TX" : "RX");
        std::string out = buf, chars;
        for (size_t i = 0; i < 16; ++i) {
            if (i < e.bytes.size()) {
                const unsigned char c = static_cast<unsigned char>(e.bytes[i]);
                std::snprintf(buf, sizeof(buf), " %02X", c);
                out += buf;
                chars += (c >= 0x20 && c < 0x7F) ? static_cast<char>(c) : '.';
            } else {
                out += "   ";
            }
        }
        return out + "  " + chars;
    }
};

struct UiState {
    // Visibility & execution
    bool overlay_visible = true;
    bool paused = false;

    // Telemetry
    uint64_t cycles = 0;
    int frames = 0;
    double fps = 0.0;
    double mhz = 0.0;
    int video_w = 640;
    int video_h = 400;
    bool cpu_halted = false;
    uint16_t last_io_addr = 0;
    uint16_t last_io_data = 0;
    int drive_led[4] = {0, 0, 0, 0}; // A: B: C: D:, 0 = off, 1 = in use, 2 = writing
    bool mouse_grabbed = false;

    // Video & Audio settings
    int monitor_mode = 0;   // 0=CM-1 Color RGB, 1=green tint, 2=amber tint, 3=VM-1
    bool aspect_4_3 = true;
    bool scanlines = false;
    bool fullscreen = false;
    bool fullscreen_changed = false;
    bool audio_available = false;
    int audio_rate = 48000;
    bool audio_muted = false;

    // Hardware & Media status
    std::string bios_path;
    int ram_kb = 768;       // 128, 256, 384, 512, 640, 768, 896
    bool ram_kb_changed = false;
    bool hdc_en = true;
    bool hdc_en_changed = false;
    bool hires_board = true;
    bool floppy_fast = true;
    bool hires_board_changed = false;
    std::string floppy_path[2];
    size_t floppy_size[2] = {0, 0};
    bool floppy_ro[2] = {false, false};
    bool floppy_dirty[2] = {false, false};
    bool floppy_imd[2] = {false, false};
    std::string hd_path[2];
    size_t hd_size[2] = {0, 0};
    bool hd_ro[2] = {false, false};
    bool hd_dirty[2] = {false, false};

    // Live subsystem log toggles (bound to sim_main flags)
    bool *log_io = nullptr;
    bool *log_fdc = nullptr;
    bool *log_hdc = nullptr;
    bool *log_vpac = nullptr;

    // One-shot action requests consumed by sim_main
    bool req_reset = false;
    bool req_screenshot = false;
    bool req_swap_floppies = false;
    bool req_quit = false;

    int req_mount_floppy_drv = -1;
    std::string req_mount_floppy_path;
    bool req_mount_floppy_ro = false;
    int req_eject_floppy_drv = -1;

    int req_mount_hd = -1;     // 0 = C:, 1 = D:
    std::string req_mount_hd_path;
    bool req_mount_hd_ro = false;
    int req_eject_hd = -1;

    int req_create_hd = -1;    // Make a blank image and mount it as 0 = C:, 1 = D:
    std::string req_create_hd_path;
    size_t req_create_hd_size = 0;

    LogBuffer log;

    std::string status_toast;
};

class ImGuiOverlay {
public:
    ~ImGuiOverlay() { shutdown(); }

    bool init(SDL_Window *window, SDL_Renderer *renderer) {
        if (initialized_) return true;
        window_ = window;
        renderer_ = renderer;

        IMGUI_CHECKVERSION();
        ctx_ = ImGui::CreateContext();
        if (!ctx_) return false;

        ImGuiIO &io = ImGui::GetIO();
        io.IniFilename = nullptr; // Do not pollute working directory with imgui.ini
        io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;

        apply_tandy_style();

        if (!ImGui_ImplSDL2_InitForSDLRenderer(window_, renderer_)) {
            shutdown();
            return false;
        }
        if (!ImGui_ImplSDLRenderer2_Init(renderer_)) {
            shutdown();
            return false;
        }

        initialized_ = true;
        return true;
    }

    void shutdown() {
        if (!ctx_) return;
        if (initialized_) {
            ImGui_ImplSDLRenderer2_Shutdown();
            ImGui_ImplSDL2_Shutdown();
            initialized_ = false;
        }
        ImGui::DestroyContext(ctx_);
        ctx_ = nullptr;
        window_ = nullptr;
        renderer_ = nullptr;
    }

    void process_event(const SDL_Event &ev) {
        if (!initialized_) return;
        ImGui_ImplSDL2_ProcessEvent(&ev);
    }

    void clear_mouse_input() {
        if (!initialized_) return;
        ImGuiIO &io = ImGui::GetIO();
        io.AddMousePosEvent(-FLT_MAX, -FLT_MAX);
        for (int b = 0; b < 5; ++b) {
            io.AddMouseButtonEvent(b, false);
        }
    }

    bool want_capture_mouse() const {
        if (!initialized_ || !overlay_visible_) return false;
        return ImGui::GetIO().WantCaptureMouse;
    }

    // Instantaneous hit-test using recorded UI geometry so fast clicks between
    // Verilator frames never steal mouse focus from ImGui menus or windows.
    bool captures_mouse_at(int x, int y) const {
        if (!initialized_ || !overlay_visible_) return false;
        if (any_popup_open_) return true;
        if (y < last_menu_bar_h_) return true;
        if (ImGui::GetIO().WantCaptureMouse) return true;
        const float fx = static_cast<float>(x);
        const float fy = static_cast<float>(y);
        for (const auto &r : window_rects_) {
            if (fx >= r.x0 && fx <= r.x1 && fy >= r.y0 && fy <= r.y1) {
                return true;
            }
        }
        return false;
    }

    bool want_capture_keyboard() const {
        if (!initialized_ || !overlay_visible_) return false;
        return ImGui::GetIO().WantCaptureKeyboard;
    }

    int top_bar_height() const {
        return last_menu_bar_h_;
    }

    void render(UiState &ui) {
        if (!initialized_) return;
        overlay_visible_ = ui.overlay_visible;
        window_rects_.clear();
        if (!ui.overlay_visible) {
            last_menu_bar_h_ = 0;
            any_popup_open_ = false;
            return;
        }

        ImGui_ImplSDLRenderer2_NewFrame();
        ImGui_ImplSDL2_NewFrame();
        ImGui::NewFrame();

        draw_main_menu_bar(ui);
        if (show_status_win_)   draw_status_window(ui);
        if (show_drives_win_)   draw_drives_window(ui);
        if (show_hardware_win_) draw_hardware_window(ui);
        if (show_controls_win_) draw_controls_window();
        ui.log.recording = show_log_win_;
        if (show_log_win_)      draw_log_window(ui);
        any_popup_open_ = ImGui::IsPopupOpen(nullptr, ImGuiPopupFlags_AnyPopupId);

        ImGui::Render();
        const ImGuiIO &io = ImGui::GetIO();
        float prev_sx = 1.0f, prev_sy = 1.0f;
        SDL_RenderGetScale(renderer_, &prev_sx, &prev_sy);
        if (io.DisplayFramebufferScale.x > 0.0f && io.DisplayFramebufferScale.y > 0.0f) {
            SDL_RenderSetScale(renderer_, io.DisplayFramebufferScale.x, io.DisplayFramebufferScale.y);
        }
        ImGui_ImplSDLRenderer2_RenderDrawData(ImGui::GetDrawData(), renderer_);
        SDL_RenderSetScale(renderer_, prev_sx, prev_sy);
        SDL_RenderSetViewport(renderer_, nullptr);
    }

private:
    static void apply_tandy_style() {
        ImGui::StyleColorsDark();
        ImGuiStyle &s = ImGui::GetStyle();
        s.WindowRounding    = 4.0f;
        s.FrameRounding     = 3.0f;
        s.GrabRounding      = 3.0f;
        s.PopupRounding     = 4.0f;
        s.WindowBorderSize  = 1.0f;
        s.FramePadding      = ImVec2(6.0f, 3.0f);
        s.ItemSpacing       = ImVec2(8.0f, 5.0f);

        // Classic Tandy 2000 dark charcoal & phosphor-green / warm-gray accents
        ImVec4 *c = s.Colors;
        c[ImGuiCol_WindowBg]      = ImVec4(0.08f, 0.10f, 0.09f, 0.93f);
        c[ImGuiCol_MenuBarBg]     = ImVec4(0.10f, 0.12f, 0.11f, 0.97f);
        c[ImGuiCol_TitleBg]       = ImVec4(0.11f, 0.15f, 0.13f, 0.96f);
        c[ImGuiCol_TitleBgActive] = ImVec4(0.16f, 0.25f, 0.20f, 0.98f);
        c[ImGuiCol_Header]        = ImVec4(0.18f, 0.36f, 0.26f, 0.65f);
        c[ImGuiCol_HeaderHovered] = ImVec4(0.24f, 0.48f, 0.34f, 0.85f);
        c[ImGuiCol_Button]        = ImVec4(0.17f, 0.28f, 0.22f, 0.85f);
        c[ImGuiCol_ButtonHovered] = ImVec4(0.24f, 0.42f, 0.32f, 0.95f);
        c[ImGuiCol_CheckMark]     = ImVec4(0.32f, 0.92f, 0.48f, 1.00f);
        c[ImGuiCol_SliderGrab]    = ImVec4(0.32f, 0.92f, 0.48f, 0.90f);
    }

    // A lamp and its label: green while the drive is in use, red while it writes
    static void draw_drive_led(const char *label, int state) {
        const ImU32 col = state == 2 ? IM_COL32(255, 70, 50, 255) : state == 1 ? IM_COL32(75, 242, 115, 255)
                                                                               : IM_COL32(55, 62, 60, 255);
        const float h = ImGui::GetTextLineHeight(), radius = h * 0.32f, x = ImGui::GetCursorScreenPos().x;
        ImGui::Dummy(ImVec2(radius * 2.0f, h));
        ImGui::SameLine(0.0f, 3.0f);
        if (state) ImGui::TextUnformatted(label);
        else       ImGui::TextDisabled("%s", label);
        const float y = ImGui::GetItemRectMin().y + h * 0.5f; // In line with the label, in the menu bar too
        ImGui::GetWindowDrawList()->AddCircleFilled(ImVec2(x + radius, y), radius, col);
    }

    static void draw_drive_leds(const UiState &ui) {
        static constexpr const char *kNames[4] = {"A", "B", "C", "D"};
        for (int d = 0; d < 4; ++d) {
            if (d) ImGui::SameLine(0.0f, 7.0f);
            draw_drive_led(kNames[d], ui.drive_led[d]);
        }
    }

    static const char *monitor_name(int mode) {
        switch (mode) {
            case 1:  return "Green Mono";
            case 2:  return "Amber Mono";
            case 3:  return "VM-1";
            default: return "CM-1 Color";
        }
    }

    void draw_main_menu_bar(UiState &ui) {
        if (ImGui::BeginMainMenuBar()) {
            last_menu_bar_h_ = static_cast<int>(ImGui::GetWindowHeight());

            if (ImGui::BeginMenu("Machine")) {
                if (ImGui::MenuItem(ui.paused ? "Resume" : "Pause", "Ctrl+Shift+P")) {
                    ui.paused = !ui.paused;
                }
                if (ImGui::MenuItem("Hard Reset", "Ctrl+Shift+R")) {
                    ui.req_reset = true;
                }
                ImGui::Separator();
                if (ImGui::BeginMenu("RAM Size")) {
                    static constexpr int kRamSizes[] = {128, 256, 384, 512, 640, 768, 896};
                    for (int kb : kRamSizes) {
                        char label[32];
                        std::snprintf(label, sizeof(label), "%d KB", kb);
                        if (ImGui::MenuItem(label, nullptr, ui.ram_kb == kb)) {
                            if (ui.ram_kb != kb) {
                                ui.ram_kb = kb;
                                ui.ram_kb_changed = true;
                            }
                        }
                    }
                    ImGui::EndMenu();
                }
                if (ImGui::MenuItem("Tandy 2000HD (WD1010 HDC)", nullptr, &ui.hdc_en)) {
                    ui.hdc_en_changed = true;
                }
                ImGui::MenuItem("Fast Floppy Drives", nullptr, &ui.floppy_fast);
                if (ImGui::MenuItem("Hi-Res Graphics Board (resets)", nullptr, &ui.hires_board)) {
                    ui.hires_board_changed = true;
                }
                ImGui::Separator();
                if (ImGui::MenuItem("Save Screenshot (PNG)", "Ctrl+Shift+S")) {
                    ui.req_screenshot = true;
                }
                if (ImGui::MenuItem("Hide UI Overlay", "Ctrl+Shift+O")) {
                    ui.overlay_visible = false;
                }
                ImGui::Separator();
                if (ImGui::MenuItem("Quit", "Ctrl+Shift+Q")) {
                    ui.req_quit = true;
                }
                ImGui::EndMenu();
            }

            if (ImGui::BeginMenu("Video")) {
                if (ImGui::MenuItem("CM-1 Color RGB", nullptr, ui.monitor_mode == 0)) {
                    ui.monitor_mode = 0;
                }
                if (ImGui::MenuItem("CM-1 Tinted Green", nullptr, ui.monitor_mode == 1)) {
                    ui.monitor_mode = 1;
                }
                if (ImGui::MenuItem("CM-1 Tinted Amber", nullptr, ui.monitor_mode == 2)) {
                    ui.monitor_mode = 2;
                }
                if (ImGui::MenuItem("VM-1 Monochrome", nullptr, ui.monitor_mode == 3)) {
                    ui.monitor_mode = 3;
                }
                ImGui::Separator();
                ImGui::MenuItem("4:3 CRT Aspect Ratio", nullptr, &ui.aspect_4_3);
                ImGui::MenuItem("CRT Scanlines", nullptr, &ui.scanlines);
                ImGui::Separator();
                if (ImGui::MenuItem("Fullscreen", "Ctrl+Shift+F", &ui.fullscreen)) {
                    ui.fullscreen_changed = true;
                }
                ImGui::EndMenu();
            }

            if (ImGui::BeginMenu("Audio")) {
                if (!ui.audio_available) {
                    ImGui::TextDisabled("Audio disabled (--no-audio)");
                } else {
                    ImGui::MenuItem("Mute Speaker", "Ctrl+Shift+M", &ui.audio_muted);
                    ImGui::TextDisabled("Sample Rate: %d Hz", ui.audio_rate);
                }
                ImGui::EndMenu();
            }

            if (ImGui::BeginMenu("Drives")) {
                if (ImGui::MenuItem("Drives & Media Manager...", nullptr, &show_drives_win_)) {}
                if (ImGui::MenuItem("Swap Floppy A <-> B", "Ctrl+Shift+X")) {
                    ui.req_swap_floppies = true;
                }
                ImGui::Separator();
                ImGui::TextDisabled("A: %s", ui.floppy_path[0].empty() ? "<empty>" : basename_cstr(ui.floppy_path[0]));
                ImGui::TextDisabled("B: %s", ui.floppy_path[1].empty() ? "<empty>" : basename_cstr(ui.floppy_path[1]));
                for (int h = 0; h < 2; ++h) {
                    ImGui::TextDisabled("%c: %s", 'C' + h, ui.hd_path[h].empty() ? "<none>" : basename_cstr(ui.hd_path[h]));
                }
                ImGui::EndMenu();
            }

            if (ImGui::BeginMenu("Windows")) {
                ImGui::MenuItem("Status & Drive LEDs", nullptr, &show_status_win_);
                ImGui::MenuItem("Drives & Media", nullptr, &show_drives_win_);
                ImGui::MenuItem("Hardware & Debug Logs", nullptr, &show_hardware_win_);
                ImGui::MenuItem("Serial & I/O Log", nullptr, &show_log_win_);
                ImGui::MenuItem("Controls & Hotkeys", nullptr, &show_controls_win_);
                ImGui::EndMenu();
            }

            // Compact right-aligned live status strip
            const float right_w = 330.0f + (ui.paused ? 65.0f : 0.0f);
            float avail = ImGui::GetContentRegionAvail().x;
            if (avail > right_w) {
                ImGui::SameLine(ImGui::GetCursorPosX() + avail - right_w);
            } else {
                ImGui::SameLine();
            }
            if (ui.paused) {
                ImGui::TextColored(ImVec4(1.0f, 0.78f, 0.20f, 1.0f), "[PAUSED]");
                ImGui::SameLine();
            }
            draw_drive_leds(ui);
            ImGui::SameLine(0.0f, 10.0f);
            ImGui::TextDisabled("%dx%d | %.1f FPS | %.2f MHz", ui.video_w, ui.video_h, ui.fps, ui.mhz);

            ImGui::EndMainMenuBar();
        }
    }

    void draw_status_window(UiState &ui) {
        ImGui::SetNextWindowSize(ImVec2(360.0f, 0.0f), ImGuiCond_FirstUseEver);
        const bool open = ImGui::Begin("Status & Drive LEDs", &show_status_win_);
        record_current_window_rect();
        if (open) {
            ImGui::Text("Speed: %.1f FPS (%.2f MHz)", ui.fps, ui.mhz);
            ImGui::Text("Cycles: %llu   Frames: %d",
                        static_cast<unsigned long long>(ui.cycles), ui.frames);
            ImGui::Text("Video: %dx%d  %s", ui.video_w, ui.video_h, monitor_name(ui.monitor_mode));
            ImGui::Text("CPU: %s", ui.cpu_halted ? "HALTED" : "Running");
            ImGui::Text("Mouse: %s", ui.mouse_grabbed ? "Captured (RCtrl=release)" : "Free (Click screen)");

            ImGui::Separator();
            ImGui::Text("Drives:");
            ImGui::SameLine();
            draw_drive_leds(ui);
            ImGui::TextDisabled("Green: in use   Red: writing");

            ImGui::Separator();
            if (ImGui::Button(ui.paused ? "Resume" : "Pause")) ui.paused = !ui.paused;
            ImGui::SameLine();
            if (ImGui::Button("Screenshot")) ui.req_screenshot = true;
            ImGui::SameLine();
            if (ImGui::Button("Reset")) ui.req_reset = true;
        }
        ImGui::End();
    }

    void draw_drives_window(UiState &ui) {
        ImGui::SetNextWindowSize(ImVec2(480.0f, 0.0f)); // Always as high as its contents, so messages show
        const bool open = ImGui::Begin("Drives & Media", &show_drives_win_);
        record_current_window_rect();
        if (open) {
            for (int d = 0; d < 2; ++d) {
                ImGui::PushID(d);
                char drv_letter = static_cast<char>('A' + d);
                ImGui::Text("Floppy %c: %s", drv_letter,
                            ui.floppy_path[d].empty() ? "<empty>" : ui.floppy_path[d].c_str());
                if (ui.floppy_size[d] > 0) {
                    ImGui::TextDisabled("  %zu KB%s%s%s",
                                        ui.floppy_size[d] / 1024U,
                                        ui.floppy_imd[d] ? " (IMD decoded)" : "",
                                        ui.floppy_ro[d] ? " [RO]" : "",
                                        ui.floppy_dirty[d] ? " [modified]" : "");
                }
                ImGui::SetNextItemWidth(270.0f);
                ImGui::InputText("##fd_path", mount_buf_[d], sizeof(mount_buf_[d]));
                ImGui::SameLine();
                ImGui::Checkbox("RO", &mount_ro_[d]);
                ImGui::SameLine();
                if (ImGui::Button("Mount") && mount_buf_[d][0] != '\0') {
                    ui.req_mount_floppy_drv = d;
                    ui.req_mount_floppy_path = mount_buf_[d];
                    ui.req_mount_floppy_ro = mount_ro_[d];
                }
                ImGui::SameLine();
                if (ImGui::Button("Eject")) {
                    ui.req_eject_floppy_drv = d;
                }
                ImGui::PopID();
                ImGui::Separator();
            }

            if (ImGui::Button("Swap Floppy A <-> B (Ctrl+Shift+X)")) {
                ui.req_swap_floppies = true;
            }
            ImGui::Separator();

            for (int h = 0; h < 2; ++h) {
                ImGui::PushID(100 + h);
                ImGui::Text("WD1010 Hard Disk %c: %s", 'C' + h, ui.hd_path[h].empty() ? "<none>" : ui.hd_path[h].c_str());
                if (ui.hd_size[h] > 0) {
                    ImGui::TextDisabled("  %.1f MB%s%s",
                                        static_cast<double>(ui.hd_size[h]) / (1024.0 * 1024.0),
                                        ui.hd_ro[h] ? " [RO]" : "",
                                        ui.hd_dirty[h] ? " [modified]" : "");
                }
                ImGui::SetNextItemWidth(270.0f);
                ImGui::InputText("##hd_path", hd_buf_[h], sizeof(hd_buf_[h]));
                ImGui::SameLine();
                ImGui::Checkbox("RO##hd", &hd_ro_[h]);
                ImGui::SameLine();
                if (ImGui::Button("Mount##hd") && hd_buf_[h][0] != '\0') {
                    ui.req_mount_hd = h;
                    ui.req_mount_hd_path = hd_buf_[h];
                    ui.req_mount_hd_ro = hd_ro_[h];
                }
                ImGui::SameLine();
                if (ImGui::Button("Eject##hd")) {
                    ui.req_eject_hd = h;
                }
                ImGui::PopID();
            }

            ImGui::Separator();
            ImGui::Text("New blank hard disk image:");
            ImGui::SetNextItemWidth(270.0f);
            if (ImGui::BeginCombo("Size", kHdSizes[new_hd_size_].label)) {
                for (int i = 0; i < static_cast<int>(IM_ARRAYSIZE(kHdSizes)); ++i) {
                    if (!ImGui::Selectable(kHdSizes[i].label, i == new_hd_size_)) continue;
                    // The suggested name follows the size until the user types another
                    if (!std::strcmp(new_hd_buf_, kHdSizes[new_hd_size_].file)) {
                        std::snprintf(new_hd_buf_, sizeof(new_hd_buf_), "%s", kHdSizes[i].file);
                    }
                    new_hd_size_ = i;
                }
                ImGui::EndCombo();
            }
            ImGui::SetNextItemWidth(270.0f);
            ImGui::InputText("File", new_hd_buf_, sizeof(new_hd_buf_));
            for (int h = 0; h < 2; ++h) {
                if (h) ImGui::SameLine();
                if (ImGui::Button(h ? "Create as D:" : "Create as C:") && new_hd_buf_[0] != '\0') {
                    ui.req_create_hd = h;
                    ui.req_create_hd_path = new_hd_buf_;
                    ui.req_create_hd_size = kHdSizes[new_hd_size_].bytes();
                }
            }
            ImGui::TextDisabled("Then reset, start MS-DOS from a floppy and run HFORMAT");

            if (!ui.status_toast.empty()) {
                ImGui::Separator();
                ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.45f, 0.95f, 0.55f, 1.0f));
                ImGui::TextWrapped("%s", ui.status_toast.c_str());
                ImGui::PopStyleColor();
            }
        }
        ImGui::End();
    }

    void draw_hardware_window(UiState &ui) {
        ImGui::SetNextWindowSize(ImVec2(360.0f, 0.0f), ImGuiCond_FirstUseEver);
        const bool open = ImGui::Begin("Hardware & Debug Logs", &show_hardware_win_);
        record_current_window_rect();
        if (open) {
            ImGui::Text("Machine Profile (Tandy 2000 / 2000HD):");
            ImGui::BulletText("CPU        : Intel 80186 (s80x86)");
            ImGui::BulletText("BIOS ROM   : %s", ui.bios_path.empty() ? "<none>" : basename_cstr(ui.bios_path));
            ImGui::BulletText("System RAM : %d KB", ui.ram_kb);
            ImGui::BulletText("HDC (C: D:): %s", ui.hdc_en ? "Enabled (WD1010)" : "Disabled");
            ImGui::BulletText("Video      : CRT9007 VPAC%s", ui.hires_board ? " + 3-plane Hi-Res" : "");

            ImGui::Separator();
            ImGui::Text("Last I/O Port: 0x%04X  Data: 0x%04X", ui.last_io_addr, ui.last_io_data);

            ImGui::Separator();
            ImGui::Text("Console Trace Logs (stdout):");
            if (ui.log_io)   ImGui::Checkbox("All I/O (--log-io)", ui.log_io);
            if (ui.log_fdc)  ImGui::Checkbox("Floppy FDC (--log-fdc)", ui.log_fdc);
            if (ui.log_hdc)  ImGui::Checkbox("Hard Disk HDC (--log-hdc)", ui.log_hdc);
            if (ui.log_vpac) ImGui::Checkbox("CRT9007 VPAC (--log-vpac)", ui.log_vpac);
        }
        ImGui::End();
    }

    // The list of one log tab, following the newest line unless the user has scrolled up
    template <class Entries>
    static void draw_log_list(const Entries &entries, const char *empty) {
        if (ImGui::BeginChild("list", ImVec2(0.0f, 0.0f), ImGuiChildFlags_Borders, ImGuiWindowFlags_HorizontalScrollbar)) {
            if (entries.empty()) ImGui::TextDisabled("%s", empty);
            const bool at_end = ImGui::GetScrollY() >= ImGui::GetScrollMaxY();
            ImGuiListClipper clip;
            clip.Begin(static_cast<int>(entries.size()));
            while (clip.Step()) {
                for (int i = clip.DisplayStart; i < clip.DisplayEnd; ++i) {
                    ImGui::TextUnformatted(LogBuffer::text(entries[static_cast<size_t>(i)]).c_str());
                }
            }
            if (at_end) ImGui::SetScrollHereY(1.0f);
        }
        ImGui::EndChild();
    }

    template <class Entries>
    static void draw_log_buttons(Entries &entries) {
        if (ImGui::Button("Copy All")) {
            std::string all;
            for (const auto &e : entries) all += LogBuffer::text(e) + "\n";
            ImGui::SetClipboardText(all.c_str());
        }
        ImGui::SameLine();
        if (ImGui::Button("Clear")) entries.clear();
    }

    void draw_log_window(UiState &ui) {
        ImGui::SetNextWindowSize(ImVec2(620.0f, 320.0f), ImGuiCond_FirstUseEver);
        const bool open = ImGui::Begin("Serial & I/O Log", &show_log_win_);
        record_current_window_rect();
        if (open && ImGui::BeginTabBar("tabs")) {
            LogBuffer &log = ui.log;
            if (ImGui::BeginTabItem("Serial")) {
                draw_log_buttons(log.serial);
                draw_log_list(log.serial, "Nothing sent or received on the serial port yet");
                ImGui::EndTabItem();
            }
            if (ImGui::BeginTabItem("I/O Ports")) {
                ImGui::Checkbox("Floppy", &log.show_fdc);
                ImGui::SameLine();
                ImGui::Checkbox("Hard disk", &log.show_hdc);
                ImGui::SameLine();
                ImGui::Checkbox("Video", &log.show_vpac);
                ImGui::SameLine();
                ImGui::Checkbox("All ports", &log.show_all);
                ImGui::SameLine();
                draw_log_buttons(log.io);
                draw_log_list(log.io, "No access to these ports since this window was opened");
                ImGui::EndTabItem();
            }
            ImGui::EndTabBar();
        }
        ImGui::End();
    }

    void draw_controls_window() {
        ImGui::SetNextWindowSize(ImVec2(410.0f, 0.0f), ImGuiCond_FirstUseEver);
        const bool open = ImGui::Begin("Controls & Hotkeys", &show_controls_win_);
        record_current_window_rect();
        if (open) {
            ImGui::BulletText("Click screen : Capture mouse");
            ImGui::BulletText("Right Ctrl / Ctrl+Shift+G : Release mouse");
            ImGui::BulletText("F1 - F12 : Passed directly to Tandy 2000");
            ImGui::BulletText("Scroll Lock : Tandy 2000 HOLD key");
            ImGui::BulletText("Ctrl+Shift+O : Toggle ImGui Overlay");
            ImGui::BulletText("Ctrl+Shift+P : Pause / Resume simulation");
            ImGui::BulletText("Ctrl+Shift+F : Toggle Fullscreen");
            ImGui::BulletText("Ctrl+Shift+M : Mute / Unmute Audio");
            ImGui::BulletText("Ctrl+Shift+R : Hard Reset");
            ImGui::BulletText("Ctrl+Shift+S : Save PNG Screenshot");
            ImGui::BulletText("Ctrl+Shift+X : Swap Floppy A <-> B");
            ImGui::BulletText("Ctrl+Shift+Q : Quit");
        }
        ImGui::End();
    }

    void record_current_window_rect() {
        const ImVec2 pos = ImGui::GetWindowPos();
        const ImVec2 sz  = ImGui::GetWindowSize();
        constexpr float pad = 4.0f;
        window_rects_.push_back({pos.x - pad, pos.y - pad, pos.x + sz.x + pad, pos.y + sz.y + pad});
    }

    static const char *basename_cstr(const std::string &path) {
        size_t pos = path.find_last_of("/\\");
        return (pos == std::string::npos) ? path.c_str() : (path.c_str() + pos + 1);
    }

    struct UiRect {
        float x0, y0, x1, y1;
    };

    SDL_Window   *window_ = nullptr;
    SDL_Renderer *renderer_ = nullptr;
    ImGuiContext *ctx_ = nullptr;
    bool          initialized_ = false;
    bool          overlay_visible_ = false;
    bool          any_popup_open_ = false;
    int           last_menu_bar_h_ = 0;
    std::vector<UiRect> window_rects_;

    bool show_status_win_   = false;
    bool show_drives_win_   = false;
    bool show_hardware_win_ = false;
    bool show_controls_win_ = false;
    bool show_log_win_      = false;

    char mount_buf_[2][512] = {{0}, {0}};
    bool mount_ro_[2] = {false, false};
    char hd_buf_[2][512] = {{0}, {0}};
    bool hd_ro_[2] = {false, false};
    int  new_hd_size_ = 1; // 10 MB
    char new_hd_buf_[512] = "hd10m.img";
};

} // namespace tandy2k_imgui

#endif // defined(USE_SDL2) && defined(USE_IMGUI)
