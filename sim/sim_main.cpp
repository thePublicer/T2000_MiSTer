//============================================================================
//  Tandy 2000 / Tandy 2000HD - Verilator C++ Simulation Harness (SDL2 GUI)
//
//  Supports:
//    --bios <file>             Load 8 KB interleaved BIOS ROM (boot.rom)
//    --rom-lo <u48> --rom-hi <u47>  Auto-interleave 4 KB even/odd BIOS ROMs
//    --fdd0 <file>             Mount Floppy A: (.img/.dsk or .imd)
//    --fdd1 <file>             Mount Floppy B: (.img/.dsk or .imd)
//    --fdd0-ro / --fdd1-ro     Mount Floppy A:/B: read-only
//    --hdd <file>              Mount WD1010 Hard Disk C: (raw image, 5 to 30 MB)
//    --hdd-ro                  Mount Hard Disk C: read-only
//    --hdd2 <file> / --hdd2-ro  Second hard disk, D:
//    --ram <128..896>          System RAM size in KB (default: 768)
//    --no-hdc                  Disable Tandy 2000HD WD1010 HDC
//    --no-hires                Remove the Hi-Res graphics board
//    --real-floppy             Floppy drives at the speed of real ones (default: no delays)
//    --serial-loopback         Loopback plug on the serial port
//    --gui / --headless        Enable SDL2 GUI (default if built with SDL2)
//    --no-imgui                Disable Dear ImGui overlay in GUI mode
//    --no-audio                Disable SDL2 audio output
//    --audio-rate <Hz>         Audio sample rate (default: 48000)
//    --scale <N>               Initial window scale factor (default: 1)
//    --monitor <color|green|amber|vm1>  Color picture, tinted, or the VM-1 connector (default: color)
//    --scanlines               Enable CRT scanline overlay
//    --grab-mouse              Capture mouse on startup
//    --cycles <N>              Max clk_sys cycles (0 = unlimited in GUI)
//    --frames <N>              Stop after N completed video frames
//    --stop-on-hlt             Stop when CPU executes HLT
//    --screenshot <out.png>    Save final captured frame as PNG
//    --shot-frames <f1,f2,...> Save intermediate frames as <base>_f<N>.png
//    --keys <f:tok,...>        Inject timed PS/2 keystrokes (headless/scripted)
//    --control <folder>        Take commands while running from <folder>/in (headless; see Readme.md)
//    --wav <out.wav>           Record stereo 16-bit PCM audio to WAV
//    --printer <out.bin>       Save everything sent to the printer port
//    --printer-img <file>      Mount a fixed-size printer output file, as on MiSTer
//    --trace <out.vcd>         Write VCD waveform trace (if built with TRACE=1)
//    --log-io / --log-fdc / --log-hdc / --log-vpac  Subsystem trace logs
//============================================================================

#include <algorithm>
#include <cctype>
#include <chrono>
#include <csignal>
#include <cstddef>
#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#ifndef _WIN32
#include <unistd.h>
#endif

#ifdef USE_LIBPNG
#include <png.h>
#endif

#include "Vtandy2k_top.h"
#include "verilated.h"
#ifdef USE_TRACE
#include "verilated_vcd_c.h"
#endif
#ifdef USE_SDL2
#include "sdl_frontend.hpp"
#endif

static uint64_t g_sim_time = 0;
double sc_time_stamp() { return static_cast<double>(g_sim_time); }

namespace {

constexpr uint64_t CLK_SYS_HZ = 56000000ULL;
constexpr int FB_MAX_W = 1350;  // 135 characters of 10 dots
constexpr int FB_MAX_H = 1024;

uint8_t to_bcd(int v) {
    if (v < 0) v = 0;
    if (v > 99) v = 99;
    return static_cast<uint8_t>(((v / 10) << 4) | (v % 10));
}

void fill_host_rtc(uint32_t &w0, uint32_t &w1, uint32_t &w2, bool toggle) {
    std::time_t now = std::time(nullptr);
    std::tm *lt = std::localtime(&now);
    if (!lt) {
        w0 = 0;
        w1 = 0;
        w2 = toggle ? 1U : 0U;
        return;
    }
    uint8_t sec  = to_bcd(lt->tm_sec % 60);
    uint8_t min  = to_bcd(lt->tm_min % 60);
    uint8_t hour = to_bcd(lt->tm_hour % 24);
    uint8_t day  = to_bcd(lt->tm_mday);
    uint8_t mon  = to_bcd(lt->tm_mon + 1);
    uint8_t year = to_bcd(lt->tm_year % 100);
    uint8_t dow  = static_cast<uint8_t>(lt->tm_wday & 7);
    w0 = static_cast<uint32_t>(sec)
       | (static_cast<uint32_t>(min) << 8)
       | (static_cast<uint32_t>(hour) << 16)
       | (static_cast<uint32_t>(day) << 24);
    w1 = static_cast<uint32_t>(mon)
       | (static_cast<uint32_t>(year) << 8)
       | (static_cast<uint32_t>(dow) << 16);
    w2 = toggle ? 1U : 0U;
}

bool read_file(const std::string &path, std::vector<uint8_t> &out) {
    std::ifstream f(path, std::ios::binary | std::ios::ate);
    if (!f) {
        std::cerr << "Error: cannot open file: " << path << "\n";
        return false;
    }
    std::streamsize sz = f.tellg();
    if (sz < 0) {
        std::cerr << "Error: invalid file size: " << path << "\n";
        return false;
    }
    f.seekg(0, std::ios::beg);
    out.resize(static_cast<size_t>(sz));
    if (sz > 0 && !f.read(reinterpret_cast<char *>(out.data()), sz)) {
        std::cerr << "Error: failed reading file: " << path << "\n";
        return false;
    }
    return true;
}

bool write_file(const std::string &path, const std::vector<uint8_t> &data) {
    std::ofstream f(path, std::ios::binary);
    if (!f) {
        std::cerr << "Error: cannot open file for writing: " << path << "\n";
        return false;
    }
    if (!data.empty() && !f.write(reinterpret_cast<const char *>(data.data()),
                                  static_cast<std::streamsize>(data.size()))) {
        std::cerr << "Error: failed writing file: " << path << "\n";
        return false;
    }
    return true;
}

bool ends_with_ci(const std::string &s, const std::string &suffix) {
    if (s.size() < suffix.size()) return false;
    const size_t off = s.size() - suffix.size();
    for (size_t i = 0; i < suffix.size(); ++i) {
        if (std::tolower(static_cast<unsigned char>(s[off + i])) !=
            std::tolower(static_cast<unsigned char>(suffix[i]))) {
            return false;
        }
    }
    return true;
}

// Decode Dave Dunfield ImageDisk (.IMD) to raw linear 512-byte sector image
bool decode_imd_to_raw(const std::vector<uint8_t> &imd, std::vector<uint8_t> &raw) {
    if (imd.size() < 5 || imd[0] != 'I' || imd[1] != 'M' || imd[2] != 'D' || imd[3] != ' ') {
        return false;
    }

    size_t pos = 0;
    while (pos < imd.size() && imd[pos] != 0x1A) pos++;
    if (pos >= imd.size()) return false;
    pos++; // skip 0x1A terminator

    struct SectorRec {
        uint8_t phys_cyl, log_cyl, head, sec, stype;
        std::vector<uint8_t> data;
    };
    std::vector<SectorRec> sectors;
    int max_cyl = 0, max_head = 0, max_spt = 0;
    bool is_fs2k = false;

    while (pos + 5 <= imd.size()) {
        uint8_t cyl       = imd[pos + 1];
        uint8_t head_byte = imd[pos + 2];
        uint8_t nsec      = imd[pos + 3];
        uint8_t ssize     = imd[pos + 4];
        pos += 5;

        uint8_t head = head_byte & 0x3F;
        bool has_cmap = (head_byte & 0x80) != 0;
        bool has_hmap = (head_byte & 0x40) != 0;
        size_t sec_bytes = (ssize <= 6) ? (128ULL << ssize) : 512ULL;

        if (pos + nsec > imd.size()) break;
        std::vector<uint8_t> smap(imd.begin() + static_cast<ptrdiff_t>(pos),
                                  imd.begin() + static_cast<ptrdiff_t>(pos + nsec));
        pos += nsec;
        std::vector<uint8_t> cmap(nsec, cyl);
        if (has_cmap) {
            if (pos + nsec > imd.size()) break;
            cmap.assign(imd.begin() + static_cast<ptrdiff_t>(pos),
                        imd.begin() + static_cast<ptrdiff_t>(pos + nsec));
            pos += nsec;
        }
        std::vector<uint8_t> hmap(nsec, head);
        if (has_hmap) {
            if (pos + nsec > imd.size()) break;
            hmap.assign(imd.begin() + static_cast<ptrdiff_t>(pos),
                        imd.begin() + static_cast<ptrdiff_t>(pos + nsec));
            pos += nsec;
        }

        if (nsec > 0) {
            if (cyl > max_cyl) max_cyl = cyl;
            if (head > max_head) max_head = head;
            if (nsec > max_spt) max_spt = nsec;
        }

        for (uint8_t i = 0; i < nsec && pos < imd.size(); ++i) {
            uint8_t stype = imd[pos++];
            std::vector<uint8_t> buf(sec_bytes, 0x00);
            if (stype == 0) {
                // unavailable sector
            } else if (stype == 1 || stype == 3 || stype == 5 || stype == 7) {
                if (pos + sec_bytes > imd.size()) break;
                buf.assign(imd.begin() + static_cast<ptrdiff_t>(pos),
                           imd.begin() + static_cast<ptrdiff_t>(pos + sec_bytes));
                pos += sec_bytes;
            } else if (stype == 2 || stype == 4 || stype == 6 || stype == 8) {
                if (pos >= imd.size()) break;
                uint8_t fill = imd[pos++];
                buf.assign(sec_bytes, fill);
            } else {
                break;
            }
            if (buf.size() == 1024 && smap[i] >= 101 && smap[i] <= 105) {
                is_fs2k = true;
            }
            sectors.push_back({cyl, cmap[i], hmap[i], smap[i], stype, std::move(buf)});
        }
    }

    if (is_fs2k) {
        // Canonical 400 KB linear layout for MS Flight Simulator 2.12 (80 tracks x 10 x 512 B):
        //   Track (0,0): LBAs 0..7 = R 1..8 (512 B each)
        //   Tracks 1..79: LBAs track_idx*10 + (R-101)*2 (1024 B = 2 blocks each)
        raw.assign(409600ULL, 0xF6);
        std::vector<int> slot_prio(800, 0);
        for (const auto &s : sectors) {
            int prio = 0;
            bool clean = (s.stype == 1 || s.stype == 2);
            bool centered = (s.phys_cyl == static_cast<uint8_t>(s.log_cyl * 2)) || (s.phys_cyl == s.log_cyl);
            if (clean && centered) prio = 3;
            else if (clean)        prio = 2;
            else if (s.stype != 0) prio = 1;
            else continue;

            if (s.log_cyl == 0 && s.head == 0 && s.sec >= 1 && s.sec <= 8 && s.data.size() == 512) {
                size_t lba = static_cast<size_t>(s.sec - 1);
                if (prio > slot_prio[lba]) {
                    std::copy_n(s.data.begin(), 512, raw.begin() + static_cast<ptrdiff_t>(lba * 512ULL));
                    slot_prio[lba] = prio;
                }
            } else if (s.log_cyl < 40 && s.head < 2 && s.sec >= 101 && s.sec <= 105 && s.data.size() == 1024) {
                size_t lba = (static_cast<size_t>(s.log_cyl) * 2ULL + static_cast<size_t>(s.head)) * 10ULL +
                             static_cast<size_t>(s.sec - 101) * 2ULL;
                if (lba + 1 < 800 && prio > slot_prio[lba]) {
                    std::copy_n(s.data.begin(), 1024, raw.begin() + static_cast<ptrdiff_t>(lba * 512ULL));
                    slot_prio[lba]     = prio;
                    slot_prio[lba + 1] = prio;
                }
            }
        }
        return true;
    }

    int cyls  = (max_cyl >= 44) ? 80 : 40;
    int heads = (max_head > 0) ? 2 : 1;
    int spt   = (max_spt > 0) ? max_spt : 9;

    const size_t total_secs = static_cast<size_t>(cyls) * static_cast<size_t>(heads) * static_cast<size_t>(spt);
    raw.assign(total_secs * 512ULL, 0xF6);

    for (const auto &s : sectors) {
        if (s.sec == 0 || s.phys_cyl >= cyls || s.head >= heads || s.sec > spt) continue;
        size_t lba = (static_cast<size_t>(s.phys_cyl) * static_cast<size_t>(heads) + static_cast<size_t>(s.head)) *
                     static_cast<size_t>(spt) + static_cast<size_t>(s.sec - 1);
        size_t dst = lba * 512ULL;
        if (dst < raw.size()) {
            size_t n = std::min<size_t>(512ULL, std::min(s.data.size(), raw.size() - dst));
            std::copy_n(s.data.begin(), n, raw.begin() + static_cast<ptrdiff_t>(dst));
        }
    }
    return !sectors.empty();
}

int ram_kb_to_sel(int kb) {
    if (kb <= 128) return 0;
    if (kb <= 256) return 1;
    if (kb <= 384) return 2;
    if (kb <= 512) return 3;
    if (kb <= 640) return 4;
    if (kb <= 768) return 5;
    return 6;
}

#ifdef USE_LIBPNG
bool write_png_cropped(const std::string &path, int stride_w, int out_w, int out_h,
                       const std::vector<uint8_t> &rgb) {
    FILE *fp = std::fopen(path.c_str(), "wb");
    if (!fp) {
        std::cerr << "Error: cannot open PNG output: " << path << "\n";
        return false;
    }
    png_structp png_ptr = png_create_write_struct(PNG_LIBPNG_VER_STRING, nullptr, nullptr, nullptr);
    if (!png_ptr) {
        std::fclose(fp);
        return false;
    }
    png_infop info_ptr = png_create_info_struct(png_ptr);
    if (!info_ptr) {
        png_destroy_write_struct(&png_ptr, nullptr);
        std::fclose(fp);
        return false;
    }
    if (setjmp(png_jmpbuf(png_ptr))) {
        png_destroy_write_struct(&png_ptr, &info_ptr);
        std::fclose(fp);
        return false;
    }
    png_init_io(png_ptr, fp);
    png_set_IHDR(png_ptr, info_ptr, out_w, out_h, 8, PNG_COLOR_TYPE_RGB,
                 PNG_INTERLACE_NONE, PNG_COMPRESSION_TYPE_DEFAULT, PNG_FILTER_TYPE_DEFAULT);
    png_write_info(png_ptr, info_ptr);

    std::vector<png_bytep> rows(static_cast<size_t>(out_h));
    for (int y = 0; y < out_h; ++y) {
        rows[static_cast<size_t>(y)] =
            const_cast<png_bytep>(&rgb[static_cast<size_t>(y) * stride_w * 3]);
    }
    png_write_image(png_ptr, rows.data());
    png_write_end(png_ptr, nullptr);
    png_destroy_write_struct(&png_ptr, &info_ptr);
    std::fclose(fp);
    return true;
}
#else
// Zero-dependency RFC 2083 PNG writer (uncompressed zlib stored blocks)
uint32_t png_crc32(const uint8_t *data, size_t len) {
    uint32_t c = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; ++i) {
        c ^= data[i];
        for (int k = 0; k < 8; ++k) {
            c = (c & 1u) ? (0xEDB88320u ^ (c >> 1)) : (c >> 1);
        }
    }
    return c ^ 0xFFFFFFFFu;
}

void append_be32(std::vector<uint8_t> &buf, uint32_t v) {
    buf.push_back(static_cast<uint8_t>((v >> 24) & 0xFF));
    buf.push_back(static_cast<uint8_t>((v >> 16) & 0xFF));
    buf.push_back(static_cast<uint8_t>((v >> 8) & 0xFF));
    buf.push_back(static_cast<uint8_t>(v & 0xFF));
}

void append_png_chunk(std::vector<uint8_t> &out, const char type[4],
                      const std::vector<uint8_t> &payload) {
    append_be32(out, static_cast<uint32_t>(payload.size()));
    size_t type_pos = out.size();
    out.insert(out.end(), type, type + 4);
    out.insert(out.end(), payload.begin(), payload.end());
    append_be32(out, png_crc32(out.data() + type_pos, 4 + payload.size()));
}

bool write_png_cropped(const std::string &path, int stride_w, int out_w, int out_h,
                       const std::vector<uint8_t> &rgb) {
    const size_t row_bytes = static_cast<size_t>(out_w) * 3;
    std::vector<uint8_t> raw;
    raw.reserve(static_cast<size_t>(out_h) * (row_bytes + 1));
    for (int y = 0; y < out_h; ++y) {
        raw.push_back(0x00);
        const uint8_t *row = &rgb[static_cast<size_t>(y) * stride_w * 3];
        raw.insert(raw.end(), row, row + row_bytes);
    }

    std::vector<uint8_t> zstream;
    zstream.reserve(raw.size() + (raw.size() / 65535 + 1) * 5 + 6);
    zstream.push_back(0x78);
    zstream.push_back(0x01);

    uint32_t s1 = 1, s2 = 0;
    for (uint8_t b : raw) {
        s1 = (s1 + b) % 65521u;
        s2 = (s2 + s1) % 65521u;
    }

    size_t pos = 0;
    while (pos < raw.size()) {
        size_t chunk = std::min<size_t>(65535u, raw.size() - pos);
        uint8_t bfinal = (pos + chunk == raw.size()) ? 0x01u : 0x00u;
        uint16_t len = static_cast<uint16_t>(chunk);
        uint16_t nlen = static_cast<uint16_t>(~len);
        zstream.push_back(bfinal);
        zstream.push_back(static_cast<uint8_t>(len & 0xFF));
        zstream.push_back(static_cast<uint8_t>((len >> 8) & 0xFF));
        zstream.push_back(static_cast<uint8_t>(nlen & 0xFF));
        zstream.push_back(static_cast<uint8_t>((nlen >> 8) & 0xFF));
        zstream.insert(zstream.end(), raw.begin() + static_cast<ptrdiff_t>(pos),
                       raw.begin() + static_cast<ptrdiff_t>(pos + chunk));
        pos += chunk;
    }
    append_be32(zstream, (s2 << 16) | s1);

    std::vector<uint8_t> png;
    static const uint8_t sig[8] = {0x89, 0x50, 0x4E, 0x47, 0x0D, 0x0A, 0x1A, 0x0A};
    png.insert(png.end(), sig, sig + 8);

    std::vector<uint8_t> ihdr;
    append_be32(ihdr, static_cast<uint32_t>(out_w));
    append_be32(ihdr, static_cast<uint32_t>(out_h));
    ihdr.push_back(8);
    ihdr.push_back(2);
    ihdr.push_back(0);
    ihdr.push_back(0);
    ihdr.push_back(0);
    append_png_chunk(png, "IHDR", ihdr);
    append_png_chunk(png, "IDAT", zstream);
    append_png_chunk(png, "IEND", {});

    return write_file(path, png);
}
#endif

bool write_wav(const std::string &path, int sample_rate, const std::vector<int16_t> &stereo_samples) {
    std::ofstream f(path, std::ios::binary);
    if (!f) {
        std::cerr << "Error: cannot open WAV output: " << path << "\n";
        return false;
    }
    const uint32_t data_bytes = static_cast<uint32_t>(stereo_samples.size() * sizeof(int16_t));
    const uint32_t riff_size  = 36u + data_bytes;
    const uint16_t channels   = 2u;
    const uint16_t bits       = 16u;
    const uint32_t byte_rate  = static_cast<uint32_t>(sample_rate) * channels * (bits / 8u);
    const uint16_t block_align = channels * (bits / 8u);
    const uint32_t fmt_size   = 16u;
    const uint16_t audio_fmt  = 1u;

    f.write("RIFF", 4);
    f.write(reinterpret_cast<const char *>(&riff_size), 4);
    f.write("WAVEfmt ", 8);
    f.write(reinterpret_cast<const char *>(&fmt_size), 4);
    f.write(reinterpret_cast<const char *>(&audio_fmt), 2);
    f.write(reinterpret_cast<const char *>(&channels), 2);
    uint32_t sr = static_cast<uint32_t>(sample_rate);
    f.write(reinterpret_cast<const char *>(&sr), 4);
    f.write(reinterpret_cast<const char *>(&byte_rate), 4);
    f.write(reinterpret_cast<const char *>(&block_align), 2);
    f.write(reinterpret_cast<const char *>(&bits), 2);
    f.write("data", 4);
    f.write(reinterpret_cast<const char *>(&data_bytes), 4);
    if (!stereo_samples.empty()) {
        f.write(reinterpret_cast<const char *>(stereo_samples.data()), data_bytes);
    }
    return f.good();
}

struct VirtualDrive {
    std::string path;
    std::vector<uint8_t> data;
    bool mounted = false;
    bool readonly = false;
    bool dirty = false;
    bool imd_decoded = false;

    bool load(const std::string &p, bool ro, std::string &msg) {
        std::vector<uint8_t> raw_in;
        if (!read_file(p, raw_in)) {
            msg = "Failed to open: " + p;
            return false;
        }
        if (ends_with_ci(p, ".imd") ||
            (raw_in.size() >= 4 && raw_in[0] == 'I' && raw_in[1] == 'M' &&
             raw_in[2] == 'D' && raw_in[3] == ' ')) {
            std::vector<uint8_t> decoded;
            if (!decode_imd_to_raw(raw_in, decoded)) {
                msg = "Failed to decode IMD: " + p;
                return false;
            }
            data = std::move(decoded);
            imd_decoded = true;
            readonly = true; // Never overwrite original .IMD file
            msg = "Mounted IMD (" + std::to_string(data.size() / 1024U) + " KB, RO): " + p;
        } else {
            data = std::move(raw_in);
            imd_decoded = false;
            readonly = ro;
            msg = "Mounted (" + std::to_string(data.size() / 1024U) + " KB" +
                  (readonly ? ", RO" : "") + "): " + p;
        }
        path = p;
        mounted = true;
        dirty = false;
        return true;
    }

    bool flush_if_dirty() {
        if (!mounted || !dirty || readonly || imd_decoded || path.empty()) return true;
        if (write_file(path, data)) {
            std::cout << "Saved modified image: " << path << "\n";
            dirty = false;
            return true;
        }
        return false;
    }

    void eject() {
        flush_if_dirty();
        path.clear();
        data.clear();
        mounted = false;
        readonly = false;
        dirty = false;
        imd_decoded = false;
    }
};

#ifdef USE_IMGUI
// Makes a file of zeros for a blank hard disk. Never replaces a file that exists
bool create_blank_image(const std::string &path, size_t size, std::string &msg) {
    FILE *fp = std::fopen(path.c_str(), "wbx");
    if (!fp) {
        msg = (errno == EEXIST) ? "Not created, a file with this name exists: " + path
                                : "Cannot create " + path + ": " + std::strerror(errno);
        return false;
    }
    const std::vector<uint8_t> zeros(size, 0);
    const bool written = std::fwrite(zeros.data(), 1, size, fp) == size;
    if (std::fclose(fp) != 0 || !written) {
        std::remove(path.c_str());
        msg = "Cannot write " + path;
        return false;
    }
    return true;
}
#endif

struct ScriptKeyEvent {
    int frame;
    bool press;
    bool ext;
    uint8_t sc;
};

bool lookup_ps2_token(const std::string &raw, bool &ext, uint8_t &sc, bool &needs_shift) {
    ext = false;
    sc = 0;
    needs_shift = false;
    if (raw.empty()) return false;

    std::string low;
    low.reserve(raw.size());
    for (unsigned char c : raw) low.push_back(static_cast<char>(std::tolower(c)));

    if (raw.size() == 1) {
        unsigned char c = static_cast<unsigned char>(raw[0]);
        if (c >= 'A' && c <= 'Z') {
            needs_shift = true;
            c = static_cast<unsigned char>(c - 'A' + 'a');
        }
        switch (c) {
            case 'a': sc = 0x1C; return true;
            case 'b': sc = 0x32; return true;
            case 'c': sc = 0x21; return true;
            case 'd': sc = 0x23; return true;
            case 'e': sc = 0x24; return true;
            case 'f': sc = 0x2B; return true;
            case 'g': sc = 0x34; return true;
            case 'h': sc = 0x33; return true;
            case 'i': sc = 0x43; return true;
            case 'j': sc = 0x3B; return true;
            case 'k': sc = 0x42; return true;
            case 'l': sc = 0x4B; return true;
            case 'm': sc = 0x3A; return true;
            case 'n': sc = 0x31; return true;
            case 'o': sc = 0x44; return true;
            case 'p': sc = 0x4D; return true;
            case 'q': sc = 0x15; return true;
            case 'r': sc = 0x2D; return true;
            case 's': sc = 0x1B; return true;
            case 't': sc = 0x2C; return true;
            case 'u': sc = 0x3C; return true;
            case 'v': sc = 0x2A; return true;
            case 'w': sc = 0x1D; return true;
            case 'x': sc = 0x22; return true;
            case 'y': sc = 0x35; return true;
            case 'z': sc = 0x1A; return true;
            case '0': sc = 0x45; return true;
            case '1': sc = 0x16; return true;
            case '2': sc = 0x1E; return true;
            case '3': sc = 0x26; return true;
            case '4': sc = 0x25; return true;
            case '5': sc = 0x2E; return true;
            case '6': sc = 0x36; return true;
            case '7': sc = 0x3D; return true;
            case '8': sc = 0x3E; return true;
            case '9': sc = 0x46; return true;
            case '*': sc = 0x3E; needs_shift = true; return true;
            case '-': sc = 0x4E; return true;
            case '=': sc = 0x55; return true;
            case '[': sc = 0x54; return true;
            case ']': sc = 0x5B; return true;
            case ';': sc = 0x4C; return true;
            case ':': sc = 0x4C; needs_shift = true; return true;
            case '\'': sc = 0x52; return true;
            case ',': sc = 0x41; return true;
            case '.': sc = 0x49; return true;
            case '/': sc = 0x4A; return true;
            case ' ': sc = 0x29; return true;
            case '\\': sc = 0x5D; return true;
            case '|': sc = 0x5D; needs_shift = true; return true;
            case '`': sc = 0x0E; return true;
            case '~': sc = 0x0E; needs_shift = true; return true;
            default: return false;
        }
    }

    if (low == "space")      { sc = 0x29; return true; }
    if (low == "enter" || low == "ret") { sc = 0x5A; return true; }
    if (low == "esc")        { sc = 0x76; return true; }
    if (low == "tab")        { sc = 0x0D; return true; }
    if (low == "bksp" || low == "bs") { sc = 0x66; return true; }
    if (low == "comma")      { sc = 0x41; return true; }
    if (low == "period")     { sc = 0x49; return true; }
    if (low == "slash")      { sc = 0x4A; return true; }
    if (low == "semi")       { sc = 0x4C; return true; }
    if (low == "colon")      { sc = 0x4C; needs_shift = true; return true; }
    if (low == "caps")       { sc = 0x58; return true; }
    if (low == "numlock")    { sc = 0x77; return true; }
    if (low == "ctrl")       { sc = 0x14; return true; }
    if (low == "alt")        { sc = 0x11; return true; }
    if (low == "shift")      { sc = 0x12; return true; }
    if (low == "rshift")     { sc = 0x59; return true; }
    if (low == "hold")       { sc = 0x7E; return true; }
    if (low == "print")      { ext = true; sc = 0x7C; return true; }
    if (low == "kpplus")     { sc = 0x79; return true; }
    if (low == "kpminus")    { sc = 0x7B; return true; }
    if (low == "kpstar")     { sc = 0x7C; return true; }
    if (low == "kpslash")    { ext = true; sc = 0x4A; return true; }
    if (low == "kpenter")    { ext = true; sc = 0x5A; return true; }
    if (low == "kpdot")      { sc = 0x71; return true; }
    if (low.size() == 3 && low.compare(0, 2, "kp") == 0 && low[2] >= '0' && low[2] <= '9') {
        static const uint8_t kp[10] = {0x70, 0x69, 0x72, 0x7A, 0x6B, 0x73, 0x74, 0x6C, 0x75, 0x7D};
        sc = kp[low[2] - '0'];
        return true;
    }
    if (low == "break")      { ext = true; sc = 0x77; return true; }
    if (low == "up")         { ext = true; sc = 0x75; return true; }
    if (low == "down")       { ext = true; sc = 0x72; return true; }
    if (low == "left")       { ext = true; sc = 0x6B; return true; }
    if (low == "right")      { ext = true; sc = 0x74; return true; }
    if (low == "home")       { ext = true; sc = 0x6C; return true; }
    if (low == "end")        { ext = true; sc = 0x69; return true; }
    if (low == "ins")        { ext = true; sc = 0x70; return true; }
    if (low == "del")        { ext = true; sc = 0x71; return true; }
    if (low == "pgup")       { ext = true; sc = 0x7D; return true; }
    if (low == "pgdn")       { ext = true; sc = 0x7A; return true; }
    if (low == "f1")         { sc = 0x05; return true; }
    if (low == "f2")         { sc = 0x06; return true; }
    if (low == "f3")         { sc = 0x04; return true; }
    if (low == "f4")         { sc = 0x0C; return true; }
    if (low == "f5")         { sc = 0x03; return true; }
    if (low == "f6")         { sc = 0x0B; return true; }
    if (low == "f7")         { sc = 0x83; return true; }
    if (low == "f8")         { sc = 0x0A; return true; }
    if (low == "f9")         { sc = 0x01; return true; }
    if (low == "f10")        { sc = 0x09; return true; }
    if (low == "f11")        { sc = 0x78; return true; }
    if (low == "f12")        { sc = 0x07; return true; }
    return false;
}

bool parse_script_keys(const std::string &spec, std::vector<ScriptKeyEvent> &out) {
    size_t pos = 0;
    while (pos < spec.size()) {
        size_t comma = spec.find(',', pos);
        std::string item = spec.substr(pos, comma == std::string::npos ? std::string::npos : comma - pos);
        pos = (comma == std::string::npos) ? spec.size() : comma + 1;
        if (item.empty()) continue;
        size_t colon = item.find(':');
        if (colon == std::string::npos || colon == 0 || colon + 1 >= item.size()) {
            std::cerr << "Error: invalid --keys entry '" << item << "' (expected <frame>:<token>)\n";
            return false;
        }
        int frame = std::atoi(item.substr(0, colon).c_str());
        std::string tok = item.substr(colon + 1);
        // "+a" presses a key and leaves it down; "-a" releases it
        const char only = (tok.size() > 1 && (tok[0] == '+' || tok[0] == '-')) ? tok[0] : 0;
        if (only) tok.erase(0, 1);
        bool ext = false, needs_shift = false;
        uint8_t sc = 0;
        if (!lookup_ps2_token(tok, ext, sc, needs_shift)) {
            std::cerr << "Error: unknown key token '" << tok << "' in --keys\n";
            return false;
        }
        if (only) {
            out.push_back({frame, only == '+', ext, sc});
            continue;
        }
        if (needs_shift) out.push_back({frame, true, false, 0x12});
        out.push_back({frame, true, ext, sc});
        out.push_back({frame + 1, false, ext, sc});
        if (needs_shift) out.push_back({frame + 1, false, false, 0x12});
    }
    std::stable_sort(out.begin(), out.end(),
                     [](const ScriptKeyEvent &a, const ScriptKeyEvent &b) { return a.frame < b.frame; });
    return true;
}

struct ScriptMouseEvent {
    int frame;
    int8_t dx;    // right-positive
    int8_t dy;    // down-positive
    uint8_t btns; // bit0=L, bit1=R, bit2=M
};

bool parse_script_mouse(const std::string &spec, std::vector<ScriptMouseEvent> &out) {
    size_t pos = 0;
    while (pos < spec.size()) {
        size_t comma = spec.find(',', pos);
        std::string item = spec.substr(pos, comma == std::string::npos ? std::string::npos : comma - pos);
        pos = (comma == std::string::npos) ? spec.size() : comma + 1;
        if (item.empty()) continue;
        int frame = 0, dx = 0, dy = 0, btns = 0;
        if (std::sscanf(item.c_str(), "%d:%d:%d:%d", &frame, &dx, &dy, &btns) != 4) {
            std::cerr << "Error: invalid --mouse entry '" << item << "' (expected <frame>:<dx>:<dy>:<btns>)\n";
            return false;
        }
        dx = std::max(-127, std::min(127, dx));
        dy = std::max(-127, std::min(127, dy));
        out.push_back({frame, static_cast<int8_t>(dx), static_cast<int8_t>(dy), static_cast<uint8_t>(btns & 7)});
    }
    std::stable_sort(out.begin(), out.end(),
                     [](const ScriptMouseEvent &a, const ScriptMouseEvent &b) { return a.frame < b.frame; });
    return true;
}

bool parse_shot_frames(const std::string &spec, std::vector<int> &out) {
    size_t pos = 0;
    while (pos < spec.size()) {
        size_t comma = spec.find(',', pos);
        std::string item = spec.substr(pos, comma == std::string::npos ? std::string::npos : comma - pos);
        pos = (comma == std::string::npos) ? spec.size() : comma + 1;
        if (item.empty()) continue;
        int f = std::atoi(item.c_str());
        if (f > 0) out.push_back(f);
    }
    std::sort(out.begin(), out.end());
    out.erase(std::unique(out.begin(), out.end()), out.end());
    return true;
}

std::string make_shot_frame_path(const std::string &base, int frame) {
    std::string suffix = "_f" + std::to_string(frame) + ".png";
    if (base.size() >= 4) {
        std::string tail = base.substr(base.size() - 4);
        for (char &c : tail) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        if (tail == ".png") {
            return base.substr(0, base.size() - 4) + suffix;
        }
    }
    return base + suffix;
}

void print_usage(const char *prog) {
    std::cout
        << "Tandy 2000 / Tandy 2000HD Verilator Simulator\n"
        << "Usage: " << prog << " (--bios <boot.rom> | --rom-lo <u48> --rom-hi <u47>) [options]\n\n"
        << "Machine & Media:\n"
        << "  --bios <file>             8 KB interleaved BIOS ROM (rev2_fc000_fe000.img / boot.rom)\n"
        << "  --rom-lo <u48>            4 KB even BIOS ROM (U48)\n"
        << "  --rom-hi <u47>            4 KB odd BIOS ROM (U47)\n"
        << "  --fdd0 <file>             Mount Floppy A: (.img/.dsk or .imd)\n"
        << "  --fdd1 <file>             Mount Floppy B: (.img/.dsk or .imd)\n"
        << "  --fdd0-ro / --fdd1-ro     Mount Floppy A:/B: read-only\n"
        << "  --hdd <file>              Mount WD1010 Hard Disk C: (raw image, 5 to 30 MB)\n"
        << "  --hdd-ro                  Mount Hard Disk C: read-only\n"
        << "  --hdd2 <file>             Mount second Hard Disk D: (raw image, 5 to 30 MB)\n"
        << "  --hdd2-ro                 Mount Hard Disk D: read-only\n"
        << "  --ram <KB>                RAM size: 128,256,384,512,640,768,896 (default: 768)\n"
        << "  --no-hdc                  Disable Tandy 2000HD WD1010 HDC\n"
        << "  --no-hires                Remove the Hi-Res graphics board\n"
        << "  --real-floppy             Floppy drives at the speed of real ones\n"
        << "  --serial-loopback         Loopback plug on the serial port (DB-25 pins 2-3, 4-5 and 6-8-20-22)\n\n"
        << "Display & Audio:\n"
        << "  --gui                     Run with SDL2 GUI (default when compiled with SDL2)\n"
        << "  --headless                Run without SDL2 window or audio\n"
        << "  --no-imgui                Disable Dear ImGui overlay\n"
        << "  --no-audio                Disable SDL2 audio\n"
        << "  --audio-rate <Hz>         Audio sample rate (default: 48000)\n"
        << "  --scale <N>               Initial window scale factor (default: 1)\n"
        << "  --monitor <mode>          color (CM-1), green or amber (the same, tinted), or vm1 (monochrome connector)\n"
        << "  --scanlines               Enable CRT scanline overlay\n"
        << "  --grab-mouse              Capture mouse immediately\n\n"
        << "Run Control & Output:\n"
        << "  --cycles <N>              Max 56 MHz cycles (0 = unlimited in GUI)\n"
        << "  --frames <N>              Stop after N completed video frames\n"
        << "  --stop-on-hlt             Stop when CPU executes HLT\n"
        << "  --screenshot <out.png>    Save final captured frame as PNG\n"
        << "  --shot-frames <f1,f2,...> Save intermediate frames as <base>_f<N>.png\n"
        << "  --keys <f:tok,...>        Inject timed PS/2 keystrokes (e.g. 30:a,40:enter; +a = down only, -a = up only)\n"
        << "  --mouse <f:dx:dy:b,...>   Inject timed PS/2 mouse events (b: 1=L, 2=R, 4=M)\n"
        << "  --reset-at <f>            Reset the machine at frame f, keeping the mounted images\n"
        << "  --swap-fdd0 <f:path[:ro]> Swap Floppy A: image at frame f (optional :ro)\n"
        << "  --control <folder>        Take commands while running from <folder>/in (headless; see Readme.md)\n"
        << "  --wav <out.wav>           Record stereo 16-bit PCM audio to WAV\n"
        << "  --printer <out.bin>       Save everything sent to the printer port\n"
        << "  --printer-img <file>      Mount a fixed-size printer output file, as on MiSTer\n"
        << "  --trace <out.vcd>         Write VCD waveform trace (requires TRACE=1 build)\n"
        << "  --log-io                  Log all I/O accesses\n"
        << "  --log-fdc                 Log 8272A FDC I/O (0x0030-0x0033, 0x0080, 0x0004)\n"
        << "  --log-hdc                 Log WD1010 HDC I/O (0x026C, 0x0270-0x027F)\n"
        << "  --log-vpac                Log CRT9007 VPAC I/O (0x0100-0x01AF)\n"
        << "  --help                    Show this help message\n";
}

} // namespace

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);

    std::string bios_path;
    std::string rom_lo_path;
    std::string rom_hi_path;
    std::string fdd_path[2];
    bool fdd_ro[2] = {false, false};
    std::string hdd_path[2];
    bool hdd_ro[2] = {false, false};

    int ram_kb = 768;
    bool hdc_en = true;
    bool hires_board = true;
    bool floppy_fast = true;
    bool serial_loopback = false;

#ifdef USE_SDL2
    bool use_gui = true;
#else
    bool use_gui = false;
#endif
    bool enable_imgui = true;
    bool enable_audio = true;
    int audio_rate = 48000;
    int scale = 1;
    int monitor_mode = 0;
    bool aspect_4_3 = true;
    bool scanlines = false;
    bool grab_mouse = false;

    bool cycles_explicit = false;
    uint64_t max_cycles = 0;
    int max_frames = 0;
    bool stop_on_hlt = false;

    std::string screenshot_path;
    std::string wav_path;
    std::string printer_path, printer_img_path;
    std::string trace_path;
    std::vector<ScriptKeyEvent> script_keys;
    std::vector<ScriptMouseEvent> script_mouse;
    std::vector<int> shot_frames;
    int swap_fdd0_frame = -1;
    std::string swap_fdd0_path;
    bool swap_fdd0_ro = false;
    bool swap_fdd0_done = false;
    int reset_frame = -1;
    std::string control_dir;

    bool log_io = false;
    bool log_fdc = false;
    bool log_hdc = false;
    bool log_vpac = false;

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        auto need_val = [&](const char *flag) -> std::string {
            if (i + 1 >= argc) {
                std::cerr << "Error: missing argument for " << flag << "\n";
                std::exit(1);
            }
            return argv[++i];
        };

        if (arg == "--help" || arg == "-h") {
            print_usage(argv[0]);
            return 0;
        } else if (arg == "--bios") {
            bios_path = need_val("--bios");
        } else if (arg == "--rom-lo") {
            rom_lo_path = need_val("--rom-lo");
        } else if (arg == "--rom-hi") {
            rom_hi_path = need_val("--rom-hi");
        } else if (arg == "--fdd0") {
            fdd_path[0] = need_val("--fdd0");
        } else if (arg == "--fdd1") {
            fdd_path[1] = need_val("--fdd1");
        } else if (arg == "--fdd0-ro") {
            fdd_ro[0] = true;
        } else if (arg == "--fdd1-ro") {
            fdd_ro[1] = true;
        } else if (arg == "--hdd") {
            hdd_path[0] = need_val("--hdd");
        } else if (arg == "--hdd-ro") {
            hdd_ro[0] = true;
        } else if (arg == "--hdd2") {
            hdd_path[1] = need_val("--hdd2");
        } else if (arg == "--hdd2-ro") {
            hdd_ro[1] = true;
        } else if (arg == "--ram") {
            ram_kb = std::atoi(need_val("--ram").c_str());
        } else if (arg == "--no-hdc") {
            hdc_en = false;
        } else if (arg == "--serial-loopback") {
            serial_loopback = true;
        } else if (arg == "--real-floppy") {
            floppy_fast = false;
        } else if (arg == "--no-hires") {
            hires_board = false;
        } else if (arg == "--gui") {
            use_gui = true;
        } else if (arg == "--headless") {
            use_gui = false;
        } else if (arg == "--no-imgui") {
            enable_imgui = false;
        } else if (arg == "--no-audio") {
            enable_audio = false;
        } else if (arg == "--audio-rate") {
            audio_rate = std::atoi(need_val("--audio-rate").c_str());
        } else if (arg == "--scale") {
            scale = std::max(1, std::atoi(need_val("--scale").c_str()));
        } else if (arg == "--monitor") {
            std::string m = need_val("--monitor");
            if (m == "green") monitor_mode = 1;
            else if (m == "amber") monitor_mode = 2;
            else if (m == "vm1") monitor_mode = 3;
            else monitor_mode = 0;
        } else if (arg == "--scanlines") {
            scanlines = true;
        } else if (arg == "--grab-mouse") {
            grab_mouse = true;
        } else if (arg == "--cycles") {
            max_cycles = std::strtoull(need_val("--cycles").c_str(), nullptr, 10);
            cycles_explicit = true;
        } else if (arg == "--frames") {
            max_frames = std::atoi(need_val("--frames").c_str());
        } else if (arg == "--stop-on-hlt") {
            stop_on_hlt = true;
        } else if (arg == "--screenshot") {
            screenshot_path = need_val("--screenshot");
        } else if (arg == "--shot-frames") {
            parse_shot_frames(need_val("--shot-frames"), shot_frames);
        } else if (arg == "--keys") {
            if (!parse_script_keys(need_val("--keys"), script_keys)) return 1;
        } else if (arg == "--mouse") {
            if (!parse_script_mouse(need_val("--mouse"), script_mouse)) return 1;
        } else if (arg == "--reset-at") {
            reset_frame = std::atoi(need_val("--reset-at").c_str());
        } else if (arg == "--swap-fdd0") {
            std::string spec = need_val("--swap-fdd0");
            size_t colon = spec.find(':');
            if (colon == std::string::npos || colon == 0 || colon + 1 >= spec.size()) {
                std::cerr << "Error: invalid --swap-fdd0 entry '" << spec << "' (expected <frame>:<path>[:ro])\n";
                return 1;
            }
            swap_fdd0_frame = std::atoi(spec.substr(0, colon).c_str());
            swap_fdd0_path  = spec.substr(colon + 1);
            if (swap_fdd0_path.size() > 3 &&
                swap_fdd0_path.compare(swap_fdd0_path.size() - 3, 3, ":ro") == 0) {
                swap_fdd0_ro = true;
                swap_fdd0_path.resize(swap_fdd0_path.size() - 3);
            }
        } else if (arg == "--control") {
            control_dir = need_val("--control");
        } else if (arg == "--wav") {
            wav_path = need_val("--wav");
        } else if (arg == "--printer") {
            printer_path = need_val("--printer");
        } else if (arg == "--printer-img") {
            printer_img_path = need_val("--printer-img");
        } else if (arg == "--trace") {
            trace_path = need_val("--trace");
        } else if (arg == "--log-io") {
            log_io = true;
        } else if (arg == "--log-fdc") {
            log_fdc = true;
        } else if (arg == "--log-hdc") {
            log_hdc = true;
        } else if (arg == "--log-vpac") {
            log_vpac = true;
        } else {
            std::cerr << "Error: unknown option: " << arg << "\n";
            print_usage(argv[0]);
            return 1;
        }
    }

#ifndef USE_SDL2
    if (use_gui) {
        std::cerr << "Warning: built without SDL2 support; falling back to headless mode.\n";
        use_gui = false;
    }
#endif

    if (!control_dir.empty() && use_gui) {
        std::cerr << "Error: --control needs --headless.\n";
        return 1;
    }
    if (!use_gui && !cycles_explicit && max_frames == 0 && control_dir.empty()) {
        max_cycles = 5000000ULL;
    }

    // Load BIOS ROM
    std::vector<uint8_t> bios_rom;
    std::string bios_label;
    if (!bios_path.empty()) {
        if (!read_file(bios_path, bios_rom)) return 1;
        bios_label = bios_path;
    } else if (!rom_lo_path.empty() && !rom_hi_path.empty()) {
        std::vector<uint8_t> lo, hi;
        if (!read_file(rom_lo_path, lo) || !read_file(rom_hi_path, hi)) return 1;
        size_t n = std::min(lo.size(), hi.size());
        bios_rom.resize(n * 2);
        for (size_t i = 0; i < n; ++i) {
            bios_rom[i * 2 + 0] = lo[i];
            bios_rom[i * 2 + 1] = hi[i];
        }
        bios_label = rom_lo_path + " + " + rom_hi_path;
    } else {
        std::cerr << "Error: BIOS ROM required. Pass --bios <boot.rom> or --rom-lo <u48> --rom-hi <u47>.\n\n";
        print_usage(argv[0]);
        return 1;
    }

    if (bios_rom.size() != 8192) {
        std::cerr << "Warning: expected 8192-byte Tandy 2000 BIOS ROM, got " << bios_rom.size() << " bytes.\n";
    }

    // Load virtual drives (0=Floppy A:, 1=Floppy B:, 2=HD C:, 3=HD D:, 4=printer output)
    VirtualDrive drives[5];
    std::string toast_msg;
    for (int d = 0; d < 2; ++d) {
        if (!fdd_path[d].empty()) {
            std::string msg;
            if (!drives[d].load(fdd_path[d], fdd_ro[d], msg)) {
                std::cerr << "Error: " << msg << "\n";
                return 1;
            }
            std::cout << "FD" << char('A' + d) << ": " << msg << "\n";
        }
    }
    for (int h = 0; h < 2; ++h) {
        if (!hdd_path[h].empty()) {
            std::string msg;
            if (!drives[2 + h].load(hdd_path[h], hdd_ro[h], msg)) {
                std::cerr << "Error: " << msg << "\n";
                return 1;
            }
            std::cout << "HD " << char('C' + h) << ": " << msg << "\n";
        }
    }

    if (!printer_img_path.empty()) {
        std::string msg;
        if (!drives[4].load(printer_img_path, false, msg)) {
            std::cerr << "Error: " << msg << "\n";
            return 1;
        }
        std::cout << "Printer: " << msg << "\n";
    }

    // Create DUT
    Vtandy2k_top *dut = new Vtandy2k_top();

#ifdef USE_TRACE
    VerilatedVcdC *tfp = nullptr;
    if (!trace_path.empty()) {
        Verilated::traceEverOn(true);
        tfp = new VerilatedVcdC();
        dut->trace(tfp, 99);
        tfp->open(trace_path.c_str());
        std::cout << "Tracing VCD to: " << trace_path << "\n";
    }
#endif

    // Initialize inputs
    dut->clk_sys        = 0;
    dut->reset          = 1;
    dut->ioctl_download = 0;
    dut->ioctl_index    = 0;
    dut->ioctl_addr     = 0;
    dut->ioctl_dout     = 0;
    dut->ioctl_wr       = 0;
    dut->ps2_key        = 0;
    dut->ps2_mouse      = 0;
    dut->rtc[0]         = 0;
    dut->rtc[1]         = 0;
    dut->rtc[2]         = 0;
    dut->ram_size_sel   = ram_kb_to_sel(ram_kb);
    dut->hdc_en         = hdc_en ? 1 : 0;
    dut->hires_board    = hires_board ? 1 : 0;
    dut->floppy_fast    = floppy_fast ? 1 : 0;
    dut->speaker_mute   = 0;
    dut->monitor_sel    = monitor_mode;
    dut->ext_ram_rdata  = 0;
    dut->ext_ram_ack    = 0;
    dut->uart_rxd       = 1;
    dut->uart_cts_n     = 0;
    dut->uart_dsr_n     = 0;
    dut->uart_ri        = 1; // RI* inactive
    dut->uart_dcd       = 0;
    dut->img_mounted    = 0;
    dut->img_readonly   = 0;
    dut->img_size       = 0;
    dut->sd_ack         = 0;
    dut->sd_buff_addr   = 0;
    dut->sd_buff_dout   = 0;
    dut->sd_buff_wr     = 0;

    bool rtc_toggle = false;
    auto push_host_rtc = [&]() {
        uint32_t w0 = 0, w1 = 0, w2 = 0;
        rtc_toggle = !rtc_toggle;
        fill_host_rtc(w0, w1, w2, rtc_toggle);
        dut->rtc[0] = w0;
        dut->rtc[1] = w1;
        dut->rtc[2] = w2;
    };

    auto tick = [&]() {
        if (serial_loopback) {
            dut->uart_rxd   = dut->uart_txd;
            dut->uart_cts_n = dut->uart_rts_n;
            dut->uart_dsr_n = dut->uart_dcd = dut->uart_ri = dut->uart_dtr_n;
        }
        dut->clk_sys = 0;
        dut->eval();
#ifdef USE_TRACE
        if (tfp) tfp->dump(g_sim_time++);
#else
        g_sim_time++;
#endif
        dut->clk_sys = 1;
        dut->eval();
#ifdef USE_TRACE
        if (tfp) tfp->dump(g_sim_time++);
#else
        g_sim_time++;
#endif
    };

    auto pulse_mount = [&](int drv_idx) {
        dut->img_readonly = drives[drv_idx].readonly ? 1 : 0;
        dut->img_size     = drives[drv_idx].mounted ? static_cast<uint64_t>(drives[drv_idx].data.size()) : 0ULL;
        dut->img_mounted  = static_cast<uint8_t>(1U << drv_idx);
        tick();
        dut->img_mounted  = 0;
        tick();
    };

    auto load_bios_and_reset = [&]() {
        dut->reset = 1;
        dut->ram_size_sel = ram_kb_to_sel(ram_kb);
        dut->hdc_en = hdc_en ? 1 : 0;
        for (int i = 0; i < 16; ++i) tick();
        dut->reset = 0;

        dut->ioctl_download = 1;
        dut->ioctl_index    = 0;
        size_t limit = std::min<size_t>(bios_rom.size(), 8192);
        for (size_t i = 0; i < limit; ++i) {
            dut->ioctl_addr = static_cast<uint32_t>(i);
            dut->ioctl_dout = bios_rom[i];
            dut->ioctl_wr   = 1;
            tick();
            dut->ioctl_wr   = 0;
            tick();
        }
        dut->ioctl_download = 0;
        for (int i = 0; i < 8; ++i) tick();
        push_host_rtc();
    };

    load_bios_and_reset();
    // Report each image once, as MiSTer does. The core must remember them through later resets
    for (int d = 0; d < 5; ++d) {
        if (drives[d].mounted) pulse_mount(d);
    }

#ifdef USE_SDL2
    tandy2k_sdl::SdlFrontend sdl;
#ifdef USE_IMGUI
    tandy2k_imgui::UiState ui;
    ui.bios_path = bios_label;
    ui.ram_kb = ram_kb;
    ui.hdc_en = hdc_en;
    ui.hires_board = hires_board;
    ui.floppy_fast = floppy_fast;
    ui.monitor_mode = monitor_mode;
    ui.aspect_4_3 = aspect_4_3;
    ui.scanlines = scanlines;
    ui.log_io = &log_io;
    ui.log_fdc = &log_fdc;
    ui.log_hdc = &log_hdc;
    ui.log_vpac = &log_vpac;
#endif
    if (use_gui) {
        if (!sdl.init(960, 720, scale, enable_audio, audio_rate, grab_mouse, enable_imgui)) {
            std::cerr << "Error: failed to initialize SDL2 frontend.\n";
            delete dut;
            return 1;
        }
#ifdef USE_IMGUI
        ui.audio_available = sdl.has_audio();
        ui.audio_rate = sdl.audio_rate();
        ui.audio_muted = sdl.audio_muted;
#endif
    }
#endif

    std::cout << "BIOS: " << bios_label << " (" << bios_rom.size() << " bytes)\n";
    std::cout << "RAM: " << ram_kb << " KB | HDC: " << (hdc_en ? "Enabled" : "Disabled")
              << (hires_board ? "" : " | Hi-Res board: Removed")
              << (floppy_fast ? "" : " | Floppy: real speed")
              << " | Mode: " << (use_gui ? "SDL2 GUI" : "Headless") << "\n";

    // Framebuffer capture (RGB24)
    std::vector<uint8_t> fb(static_cast<size_t>(FB_MAX_W) * FB_MAX_H * 3, 0);
    int cur_x = 0;
    int cur_y = 0;
    int max_line_w = 0;
    int active_w = 640;
    int active_h = 400;
    bool interlaced = false;
    bool prev_de = false;
    bool prev_vs = false;
    int frames = 0;
    int screenshot_counter = 1;

    // Optional WAV capture (56 MHz -> audio_rate)
    std::vector<int16_t> wav_samples;
    uint64_t wav_phase = 0;
    int64_t wav_sum_l = 0, wav_sum_r = 0, wav_sum_n = 0;
    bool record_wav = !wav_path.empty();
    std::ofstream printer_out;
    if (!printer_path.empty()) {
        printer_out.open(printer_path, std::ios::binary);
        if (!printer_out) {
            std::cerr << "Error: cannot write printer output: " << printer_path << "\n";
            return 1;
        }
    }

    // Virtual SD card state
    int sd_active_drv = -1;
    bool sd_is_write = false;
    int sd_byte_idx = 0;
    uint32_t sd_lba = 0;
    bool sd_wr_wait_sample = false;

    uint16_t ps2_key_reg = 0;
    uint32_t ps2_mouse_reg = 0;
    size_t script_key_idx = 0;
    uint64_t last_script_key_cyc = 0;
    size_t script_mouse_idx = 0;
    uint64_t last_script_mouse_cyc = 0;
    size_t shot_frame_idx = 0;
    uint64_t cycles = 0;
    bool paused = false;
    bool running = true;

    auto get_sd_lba = [&](int d) -> uint32_t {
        if (d == 0) return dut->sd_lba0;
        if (d == 1) return dut->sd_lba1;
        if (d == 2) return dut->sd_lba2;
        if (d == 3) return dut->sd_lba3;
        return dut->sd_lba4;
    };

    auto get_sd_din = [&](int d) -> uint8_t {
        if (d == 0) return dut->sd_buff_din0;
        if (d == 1) return dut->sd_buff_din1;
        if (d == 2) return dut->sd_buff_din2;
        if (d == 3) return dut->sd_buff_din3;
        return dut->sd_buff_din4;
    };

    auto service_sd = [&]() {
        if (sd_active_drv < 0) {
            for (int d = 0; d < 5; ++d) {
                uint8_t mask = static_cast<uint8_t>(1U << d);
                if (dut->sd_rd & mask) {
                    sd_active_drv = d;
                    sd_is_write = false;
                    sd_byte_idx = 0;
                    sd_lba = get_sd_lba(d);
                    dut->sd_ack = mask;
                    break;
                }
                if (dut->sd_wr & mask) {
                    sd_active_drv = d;
                    sd_is_write = true;
                    sd_byte_idx = 0;
                    sd_wr_wait_sample = false;
                    sd_lba = get_sd_lba(d);
                    dut->sd_ack = mask;
                    break;
                }
            }
            return;
        }

        VirtualDrive &vd = drives[sd_active_drv];
        const size_t base_ofs = static_cast<size_t>(sd_lba) * 512ULL;

        if (!sd_is_write) {
            if (sd_byte_idx < 512) {
                uint8_t b = 0x00;
                if (vd.mounted && base_ofs + static_cast<size_t>(sd_byte_idx) < vd.data.size()) {
                    b = vd.data[base_ofs + static_cast<size_t>(sd_byte_idx)];
                }
                dut->sd_buff_addr = static_cast<uint16_t>(sd_byte_idx);
                dut->sd_buff_dout = b;
                dut->sd_buff_wr   = 1;
                sd_byte_idx++;
            } else {
                dut->sd_buff_wr = 0;
                dut->sd_ack     = 0;
                sd_active_drv   = -1;
            }
        } else {
            // Account for 1-cycle registered sd_buff_din in i8272_fdc.sv and tandy2k_hdc.sv
            if (sd_byte_idx < 512) {
                if (!sd_wr_wait_sample) {
                    dut->sd_buff_addr = static_cast<uint16_t>(sd_byte_idx);
                    sd_wr_wait_sample = true;
                } else {
                    uint8_t b = get_sd_din(sd_active_drv);
                    if (vd.mounted && !vd.readonly &&
                        base_ofs + static_cast<size_t>(sd_byte_idx) < vd.data.size()) {
                        vd.data[base_ofs + static_cast<size_t>(sd_byte_idx)] = b;
                        vd.dirty = true;
                    }
                    sd_byte_idx++;
                    sd_wr_wait_sample = false;
                }
            } else {
                dut->sd_ack   = 0;
                sd_active_drv = -1;
            }
        }
    };

#ifdef USE_SDL2
    // Drive lights. Most accesses are much shorter than the time between two pictures, so each one is kept
    // until it has been seen, then shown for a moment
    uint8_t  led_used = 0, led_wrote = 0;           // Bits 0-3 = A: B: C: D:, since the last picture
    uint32_t led_used_until[4] = {}, led_wrote_until[4] = {};
    int      led_state[4] = {};
    int      hd_selected = 0;
    auto update_leds = [&]() {
        const uint32_t now = SDL_GetTicks();
        for (int d = 0; d < 4; ++d) {
            if (led_used  >> d & 1) led_used_until[d]  = now + 120;
            if (led_wrote >> d & 1) led_wrote_until[d] = now + 120;
            led_state[d] = (led_wrote_until[d] > now) ? 2 : (led_used_until[d] > now) ? 1 : 0;
        }
        led_used = led_wrote = 0;
    };

    auto save_gui_screenshot = [&]() {
        char fname[128];
        std::snprintf(fname, sizeof(fname), "tandy2k_screenshot_%03d.png", screenshot_counter++);
        if (write_png_cropped(fname, FB_MAX_W, active_w, active_h, fb)) {
            toast_msg = std::string("Saved screenshot: ") + fname;
            std::cout << toast_msg << "\n";
        }
    };

    auto sync_ui_state = [&]() {
        update_leds();
#ifdef USE_IMGUI
        ui.paused = paused;
        ui.cycles = cycles;
        ui.frames = frames;
        ui.fps = sdl.last_fps();
        ui.mhz = sdl.last_mhz();
        ui.video_w = active_w;
        ui.video_h = active_h;
        ui.cpu_halted = (dut->dbg_cpu_halted != 0);
        ui.last_io_addr = dut->dbg_last_io_addr;
        ui.last_io_data = dut->dbg_last_io_data;
        std::copy(led_state, led_state + 4, ui.drive_led);
        ui.mouse_grabbed = sdl.is_mouse_grabbed();
        ui.audio_muted = sdl.audio_muted;
        ui.fullscreen = sdl.is_fullscreen();
        ui.ram_kb = ram_kb;
        ui.hdc_en = hdc_en;
        for (int d = 0; d < 2; ++d) {
            ui.floppy_path[d] = drives[d].path;
            ui.floppy_size[d] = drives[d].data.size();
            ui.floppy_ro[d] = drives[d].readonly;
            ui.floppy_dirty[d] = drives[d].dirty;
            ui.floppy_imd[d] = drives[d].imd_decoded;
        }
        for (int h = 0; h < 2; ++h) {
            ui.hd_path[h] = drives[2 + h].path;
            ui.hd_size[h] = drives[2 + h].data.size();
            ui.hd_ro[h] = drives[2 + h].readonly;
            ui.hd_dirty[h] = drives[2 + h].dirty;
        }
        ui.status_toast = toast_msg;
#endif
    };

    auto process_ui_and_sdl = [&]() {
        sdl.poll_events();

        if (sdl.quit_requested) {
            sdl.quit_requested = false;
            running = false;
        }
        if (sdl.pause_toggle_requested) {
            sdl.pause_toggle_requested = false;
            paused = !paused;
        }
        if (sdl.reset_requested) {
            sdl.reset_requested = false;
            load_bios_and_reset();
            toast_msg = "System hard reset.";
        }
        if (sdl.screenshot_requested) {
            sdl.screenshot_requested = false;
            save_gui_screenshot();
        }
        if (sdl.swap_floppies_requested) {
            sdl.swap_floppies_requested = false;
            std::swap(drives[0], drives[1]);
            pulse_mount(0);
            pulse_mount(1);
            toast_msg = "Swapped Floppy A <-> B.";
        }
#ifdef USE_IMGUI
        if (sdl.overlay_toggle_requested) {
            sdl.overlay_toggle_requested = false;
            ui.overlay_visible = !ui.overlay_visible;
        }
        paused = ui.paused;
        sdl.audio_muted = ui.audio_muted;
        monitor_mode = ui.monitor_mode;
        dut->monitor_sel = monitor_mode;
        aspect_4_3 = ui.aspect_4_3;
        scanlines = ui.scanlines;

        if (ui.fullscreen_changed) {
            ui.fullscreen_changed = false;
            sdl.set_fullscreen(ui.fullscreen);
        }
        if (ui.ram_kb_changed) {
            ui.ram_kb_changed = false;
            ram_kb = ui.ram_kb;
            load_bios_and_reset();
            toast_msg = "RAM set to " + std::to_string(ram_kb) + " KB (reset).";
        }
        if (ui.hdc_en_changed) {
            ui.hdc_en_changed = false;
            hdc_en = ui.hdc_en;
            dut->hdc_en = hdc_en ? 1 : 0;
            toast_msg = hdc_en ? "WD1010 HDC enabled." : "WD1010 HDC disabled.";
        }
        if (ui.floppy_fast != floppy_fast) {
            floppy_fast = ui.floppy_fast;
            dut->floppy_fast = floppy_fast ? 1 : 0;
            toast_msg = floppy_fast ? "Floppy drives without delays." : "Floppy drives at real speed.";
        }
        if (ui.hires_board_changed) {
            ui.hires_board_changed = false;
            hires_board = ui.hires_board;
            dut->hires_board = hires_board ? 1 : 0;
            load_bios_and_reset();
            toast_msg = hires_board ? "Hi-Res board installed (reset)." : "Hi-Res board removed (reset).";
        }
        if (ui.req_reset) {
            ui.req_reset = false;
            load_bios_and_reset();
            toast_msg = "System hard reset.";
        }
        if (ui.req_screenshot) {
            ui.req_screenshot = false;
            save_gui_screenshot();
        }
        if (ui.req_swap_floppies) {
            ui.req_swap_floppies = false;
            std::swap(drives[0], drives[1]);
            pulse_mount(0);
            pulse_mount(1);
            toast_msg = "Swapped Floppy A <-> B.";
        }
        if (ui.req_quit) {
            ui.req_quit = false;
            running = false;
        }
        if (ui.req_eject_floppy_drv >= 0 && ui.req_eject_floppy_drv < 2) {
            int d = ui.req_eject_floppy_drv;
            ui.req_eject_floppy_drv = -1;
            drives[d].eject();
            pulse_mount(d);
            toast_msg = std::string("Ejected Floppy ") + char('A' + d) + ":";
        }
        if (ui.req_mount_floppy_drv >= 0 && ui.req_mount_floppy_drv < 2) {
            int d = ui.req_mount_floppy_drv;
            ui.req_mount_floppy_drv = -1;
            drives[d].flush_if_dirty();
            std::string msg;
            if (drives[d].load(ui.req_mount_floppy_path, ui.req_mount_floppy_ro, msg)) {
                pulse_mount(d);
            }
            toast_msg = std::string("FD") + char('A' + d) + ": " + msg;
        }
        if (ui.req_eject_hd >= 0 && ui.req_eject_hd < 2) {
            int h = ui.req_eject_hd;
            ui.req_eject_hd = -1;
            drives[2 + h].eject();
            pulse_mount(2 + h);
            toast_msg = std::string("Ejected Hard Disk ") + char('C' + h) + ":";
        }
        if (ui.req_mount_hd >= 0 && ui.req_mount_hd < 2) {
            int h = ui.req_mount_hd;
            ui.req_mount_hd = -1;
            drives[2 + h].flush_if_dirty();
            std::string msg;
            if (drives[2 + h].load(ui.req_mount_hd_path, ui.req_mount_hd_ro, msg)) {
                pulse_mount(2 + h);
            }
            toast_msg = std::string("HD ") + char('C' + h) + ": " + msg;
        }
        if (ui.req_create_hd >= 0 && ui.req_create_hd < 2) {
            const int h = ui.req_create_hd;
            ui.req_create_hd = -1;
            std::string msg;
            if (create_blank_image(ui.req_create_hd_path, ui.req_create_hd_size, msg)) {
                drives[2 + h].flush_if_dirty();
                if (drives[2 + h].load(ui.req_create_hd_path, false, msg)) pulse_mount(2 + h);
            }
            toast_msg = std::string("HD ") + char('C' + h) + ": " + msg;
        }
#endif
    };
#endif

    // Live control: runs the commands in <folder>/in, one per line, in order. The machine stands still while
    // there is nothing to do, so each command starts exactly where the last one ended
    std::ofstream control_log;
    std::streamoff control_pos = 0;
    int control_wait = 0, control_frame = -1;
    auto open_control = [&](const std::string &dir) {
        control_dir = dir;
        control_pos = 0;
        control_log.close();
        control_log.clear();
        control_log.open(dir + "/log");
        if (!control_log) std::cerr << "Error: cannot write to the control folder: " << dir << "\n";
        return static_cast<bool>(control_log);
    };
    auto run_control = [&]() {
        control_frame = frames;
        while (running && frames >= control_wait) {
            std::ifstream in(control_dir + "/in", std::ios::binary);
            in.seekg(control_pos);
            std::string line;
            if (!in || !std::getline(in, line) || in.eof()) { // Nothing yet, or a line without its end
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
                continue;
            }
            control_pos = in.tellg();
            if (!line.empty() && line.back() == '\r') line.pop_back();
            std::istringstream is(line);
            std::string cmd, word, err;
            if (!(is >> cmd) || cmd[0] == '#') continue;
            int at = frames;
            if (cmd == "keys") {
                while (is >> word) {
                    if (!parse_script_keys(std::to_string(at) + ":" + word, script_keys)) err = "bad key " + word;
                    at += 3;
                }
            } else if (cmd == "type") {
                std::getline(is >> std::ws, word);
                for (char c : word) {
                    const std::string key = (c == ',') ? "comma" : (c == ' ') ? "space" : std::string(1, c);
                    bool ok = true;
                    if (c == '>') ok = parse_script_keys(std::to_string(at) + ":+shift," + std::to_string(at + 1) + ":period," +
                                                         std::to_string(at + 3) + ":-shift", script_keys), at += 3;
                    else ok = parse_script_keys(std::to_string(at) + ":" + key, script_keys);
                    if (!ok) err = "no key for " + key;
                    at += 3;
                }
            } else if (cmd == "mouse") {
                while (is >> word) {
                    if (!parse_script_mouse(std::to_string(at) + ":" + word, script_mouse)) err = "bad move " + word;
                    at++;
                }
            } else if (cmd == "wait") {
                int n = 0;
                if (is >> n && n >= 0) at += n;
                else err = "expected a number of frames";
            } else if (cmd == "shot") {
                std::getline(is >> std::ws, word);
                if (word.empty() || !write_png_cropped(control_dir + "/" + word + ".png", FB_MAX_W, active_w, active_h, fb))
                    err = "picture not saved";
            } else if (cmd == "mount" || cmd == "eject" || cmd == "save") {
                std::string path;
                is >> word;
                std::getline(is >> std::ws, path);
                const int d = (word.size() == 1) ? std::toupper(static_cast<unsigned char>(word[0])) - 'A' : -1;
                if (d < 0 || d > 3 || (path.empty() && cmd != "eject")) {
                    err = "expected a drive, A to D, and a file";
                } else if (cmd == "save") {
                    if (!drives[d].mounted || !write_file(path, drives[d].data)) err = "disk not saved";
                } else {
                    bool ro = path.size() > 3 && path.compare(path.size() - 3, 3, ":ro") == 0;
                    if (ro) path.resize(path.size() - 3);
                    VirtualDrive disk;
                    std::string msg;
                    if (cmd == "mount" && !disk.load(path, ro, msg)) {
                        err = msg;
                    } else if (!drives[d].flush_if_dirty()) {
                        err = "cannot save the disk now in the drive";
                    } else {
                        // A disk changed on both sides of the same file must be read after it was saved
                        if (cmd == "mount") disk.load(path, ro, msg);
                        drives[d] = std::move(disk);
                        pulse_mount(d);
                        at += 2;
                    }
                }
            } else if (cmd == "reset") {
                load_bios_and_reset();
            } else if (cmd == "log") {
                is >> word;
                log_io = (word == "on");
                std::cout.flush();
                std::fflush(stdout);
            } else if (cmd == "fork") {
#ifdef _WIN32
                err = "not available on Windows";
#else
                std::getline(is >> std::ws, word);
                if (word.empty()) {
                    err = "expected a folder";
                } else if (!trace_path.empty()) {
                    err = "not with --trace";
                } else {
                    std::signal(SIGCHLD, SIG_IGN);
                    std::cout.flush();
                    std::fflush(stdout);
                    const pid_t pid = fork();
                    if (pid < 0) {
                        err = "failed";
                    } else if (pid == 0) {
                        // The copy keeps its disks in memory only, and its output in its own folder
                        if (!open_control(word) || !std::freopen((word + "/out").c_str(), "w", stdout)) _exit(1);
                        for (VirtualDrive &vd : drives) vd.path.clear();
                        screenshot_path.clear();
                        record_wav = false;
                        if (printer_out.is_open()) {
                            printer_out.close();
                            printer_out.open(word + "/printer.bin", std::ios::binary);
                        }
                    }
                }
#endif
            } else if (cmd == "quit") {
                running = false;
            } else if (cmd == "log-mark") {
                // Only written to the log: sim/simctl.sh waits for it
            } else {
                err = "unknown command";
            }
            control_wait = at;
            control_log << "[" << frames << "] " << line << (err.empty() ? "" : "  ERROR: " + err) << std::endl;
        }
    };
    if (!control_dir.empty() && !open_control(control_dir)) return 1;

    // Main simulation loop
    while (running) {
        if (!control_dir.empty() && frames != control_frame) {
            run_control();
            if (!running) break;
        }
        if (max_cycles > 0 && cycles >= max_cycles) break;
        if (max_frames > 0 && frames >= max_frames) break;

#ifdef USE_SDL2
        if (use_gui && paused) {
            process_ui_and_sdl();
            sync_ui_state();
            sdl.update_title_if_due(cycles, active_w, active_h,
                                    led_state[0] != 0, led_state[1] != 0, led_state[2] || led_state[3]);
#ifdef USE_IMGUI
            sdl.present_frame(fb, FB_MAX_W, active_w, active_h, false,
                              aspect_4_3, scanlines, enable_imgui ? &ui : nullptr);
#else
            sdl.present_frame(fb, FB_MAX_W, active_w, active_h, false,
                              aspect_4_3, scanlines);
#endif
            SDL_Delay(16);
            continue;
        }
#endif

#ifdef USE_SDL2
        if (use_gui && (cycles & 0x3FFFULL) == 0) {
            process_ui_and_sdl();
            if (!running) break;
            if (sdl.pop_ps2_key(ps2_key_reg)) {
                dut->ps2_key = ps2_key_reg;
            }
            if (sdl.pop_ps2_mouse(ps2_mouse_reg)) {
                dut->ps2_mouse = ps2_mouse_reg;
            }
            if (sdl.consume_ui_dirty() || sdl.should_present_periodic(50)) {
                sync_ui_state();
                sdl.update_title_if_due(cycles, active_w, active_h,
                                        led_state[0] != 0, led_state[1] != 0, led_state[2] || led_state[3]);
#ifdef USE_IMGUI
                sdl.present_frame(fb, FB_MAX_W, active_w, active_h, false,
                                  aspect_4_3, scanlines, enable_imgui ? &ui : nullptr);
#else
                sdl.present_frame(fb, FB_MAX_W, active_w, active_h, false,
                                  aspect_4_3, scanlines);
#endif
            }
        }
#endif

        // Inject timed PS/2 keystrokes (works in headless and GUI modes)
        if (script_key_idx < script_keys.size() &&
            frames >= script_keys[script_key_idx].frame &&
            (cycles - last_script_key_cyc) >= 20000ULL) {
            const ScriptKeyEvent &ev = script_keys[script_key_idx++];
            ps2_key_reg = static_cast<uint16_t>(((ps2_key_reg ^ (1U << 10)) & (1U << 10)) |
                                                (ev.press ? (1U << 9) : 0U) |
                                                (ev.ext ? (1U << 8) : 0U) |
                                                ev.sc);
            dut->ps2_key = ps2_key_reg;
            last_script_key_cyc = cycles;
        }

        // Inject timed PS/2 mouse events (works in headless and GUI modes)
        if (script_mouse_idx < script_mouse.size() &&
            frames >= script_mouse[script_mouse_idx].frame &&
            (cycles - last_script_mouse_cyc) >= 500000ULL) {
            const ScriptMouseEvent &ev = script_mouse[script_mouse_idx++];
            int8_t ps2_dy = static_cast<int8_t>(-ev.dy); // down-positive -> PS/2 up-positive
            uint32_t toggle = (ps2_mouse_reg ^ (1U << 24)) & (1U << 24);
            uint32_t dx_u = static_cast<uint8_t>(ev.dx);
            uint32_t dy_u = static_cast<uint8_t>(ps2_dy);
            uint32_t sx = (ev.dx < 0) ? 1U : 0U;
            uint32_t sy = (ps2_dy < 0) ? 1U : 0U;
            ps2_mouse_reg = toggle | (dy_u << 16) | (dx_u << 8) | (sy << 5) | (sx << 4) | (ev.btns & 7U);
            dut->ps2_mouse = ps2_mouse_reg;
            last_script_mouse_cyc = cycles;
        }

        // Scripted reset (works in headless and GUI modes)
        if (reset_frame >= 0 && frames >= reset_frame) {
            reset_frame = -1;
            load_bios_and_reset();
            std::cout << "[frame " << frames << "] Reset\n";
        }

        // Scripted Floppy A: swap (works in headless and GUI modes)
        if (!swap_fdd0_done && swap_fdd0_frame >= 0 && frames >= swap_fdd0_frame) {
            swap_fdd0_done = true;
            std::string msg;
            if (!drives[0].load(swap_fdd0_path, swap_fdd0_ro, msg)) {
                std::cerr << "Error: --swap-fdd0 failed: " << msg << "\n";
                break;
            }
            pulse_mount(0);
            std::cout << "[frame " << frames << "] FDA swapped: " << msg
                      << (swap_fdd0_ro ? " [RO]" : "") << "\n";
        }

        tick();
        cycles++;

        // Service MiSTer virtual SD card reads/writes
        service_sd();

#ifdef USE_SDL2
        if (use_gui) {
            const bool io_wr = (dut->dbg_io_wr != 0), io_rd = (dut->dbg_io_rd != 0);
            if (io_wr || io_rd) {
                const uint16_t port = static_cast<uint16_t>(dut->dbg_bus_addr & 0xFFFFU);
                if (io_wr && port == 0x027C) hd_selected = (dut->dbg_bus_data >> 3) & 1; // SDH register
                if (port == 0x026C) hd_selected = 0;
#ifdef USE_IMGUI
                ui.log.add(cycles, port, dut->dbg_bus_data, io_wr, dut->dbg_io_word != 0);
#endif
            }
            led_used  |= static_cast<uint8_t>((dut->led_fdd0 ? 1 : 0) | (dut->led_fdd1 ? 2 : 0) |
                                              (dut->led_hd ? 4 << hd_selected : 0));
            led_wrote |= static_cast<uint8_t>(dut->sd_wr & 0xF);
        }
#endif

        // Optional subsystem logging (use dbg_bus_addr & dbg_bus_data directly on dbg_io_wr/rd)
        if ((log_io || log_fdc || log_hdc || log_vpac) && (dut->dbg_io_wr || dut->dbg_io_rd)) {
            uint16_t port = static_cast<uint16_t>(dut->dbg_bus_addr & 0xFFFFU);
            uint16_t data = dut->dbg_bus_data;
            bool is_wr = (dut->dbg_io_wr != 0);
            bool match_fdc  = (port == 0x0004 || (port >= 0x0030 && port <= 0x0033) || port == 0x0080);
            bool match_hdc  = (port == 0x026C || (port >= 0x0270 && port <= 0x027F));
            bool match_vpac = (port >= 0x0100 && port <= 0x01AF);
            if (log_io || (log_fdc && match_fdc) || (log_hdc && match_hdc) || (log_vpac && match_vpac)) {
                std::printf(dut->dbg_io_word ? "[%llu] IO %s 0x%04X = 0x%04X\n" : "[%llu] IO %s 0x%04X = 0x%02X\n",
                            static_cast<unsigned long long>(cycles),
                            is_wr ? "WR" : "RD", port, data);
            }
        }

        if (printer_out.is_open() && dut->lpr_valid) {
            printer_out.put(static_cast<char>(dut->lpr_data));
            printer_out.flush();
        }

        // Audio decimation
        int16_t al = static_cast<int16_t>(dut->audio_l);
        int16_t ar = static_cast<int16_t>(dut->audio_r);
#ifdef USE_SDL2
        if (use_gui) {
            sdl.push_audio_tick(al, ar);
        }
#endif
        if (record_wav) {
            wav_sum_l += al;
            wav_sum_r += ar;
            wav_sum_n++;
            wav_phase += static_cast<uint64_t>(audio_rate);
            if (wav_phase >= CLK_SYS_HZ) {
                wav_phase -= CLK_SYS_HZ;
                wav_samples.push_back(wav_sum_n > 0 ? static_cast<int16_t>(wav_sum_l / wav_sum_n) : 0);
                wav_samples.push_back(wav_sum_n > 0 ? static_cast<int16_t>(wav_sum_r / wav_sum_n) : 0);
                wav_sum_l = 0;
                wav_sum_r = 0;
                wav_sum_n = 0;
            }
        }

        // Video framebuffer capture on each pixel enable
        if (dut->ce_pix) {
            const bool de = (dut->vga_de != 0);
            const bool vs = (dut->vga_vs != 0);

            if (vs && !prev_vs) {
                if (cur_y > 0 || max_line_w > 0) {
                    active_w = std::max(1, std::min(max_line_w, FB_MAX_W));
                    active_h = std::max(1, std::min(interlaced ? cur_y * 2 : cur_y, FB_MAX_H));
                    frames++;
                    if (!screenshot_path.empty() && shot_frame_idx < shot_frames.size() &&
                        frames == shot_frames[shot_frame_idx]) {
                        std::string fp = make_shot_frame_path(screenshot_path, frames);
                        if (write_png_cropped(fp, FB_MAX_W, active_w, active_h, fb)) {
                            std::cout << "Screenshot written: " << fp
                                      << " (" << active_w << "x" << active_h << ")\n";
                        }
                        shot_frame_idx++;
                    }
#ifdef USE_SDL2
                    if (use_gui) {
                        process_ui_and_sdl();
                        sync_ui_state();
                        sdl.update_title_if_due(cycles, active_w, active_h,
                                                led_state[0] != 0, led_state[1] != 0, led_state[2] || led_state[3]);
#ifdef USE_IMGUI
                        sdl.present_frame(fb, FB_MAX_W, active_w, active_h, true,
                                          aspect_4_3, scanlines, enable_imgui ? &ui : nullptr);
#else
                        sdl.present_frame(fb, FB_MAX_W, active_w, active_h, true,
                                          aspect_4_3, scanlines);
#endif
                    }
#endif
                }
                cur_x = 0;
                cur_y = 0;
                max_line_w = 0;
            }

            if (de) {
                interlaced = (dut->vga_interlace != 0); // The two fields share the frame buffer
                const int fb_y = interlaced ? cur_y * 2 + (dut->vga_f1 != 0) : cur_y;
                if (cur_x < FB_MAX_W && fb_y < FB_MAX_H) {
                    size_t idx = (static_cast<size_t>(fb_y) * FB_MAX_W + static_cast<size_t>(cur_x)) * 3;
                    fb[idx + 0] = dut->vga_r;
                    fb[idx + 1] = dut->vga_g;
                    fb[idx + 2] = dut->vga_b;
                }
                cur_x++;
            } else if (prev_de && cur_x > 0) {
                if (cur_x > max_line_w) max_line_w = cur_x;
                cur_y++;
                cur_x = 0;
            }

            prev_de = de;
            prev_vs = vs;
        }

        if (stop_on_hlt && dut->dbg_cpu_halted) {
            std::cout << "CPU halted at cycle " << cycles << ".\n";
            break;
        }
    }

    // Flush dirty raw disk images on exit
    for (int d = 0; d < 5; ++d) {
        drives[d].flush_if_dirty();
    }

    if (!screenshot_path.empty()) {
        if (write_png_cropped(screenshot_path, FB_MAX_W, active_w, active_h, fb)) {
            std::cout << "Screenshot written: " << screenshot_path
                      << " (" << active_w << "x" << active_h << ")\n";
        }
    }

    if (record_wav) {
        if (write_wav(wav_path, audio_rate, wav_samples)) {
            std::cout << "WAV written: " << wav_path
                      << " (" << (wav_samples.size() / 2) << " samples @ " << audio_rate << " Hz)\n";
        }
    }

#ifdef USE_SDL2
    if (use_gui) {
        sdl.flush_audio();
        sdl.shutdown();
    }
#endif

#ifdef USE_TRACE
    if (tfp) {
        tfp->close();
        delete tfp;
    }
#endif

    std::cout << "Finished: " << cycles << " cycles, " << frames << " frames, "
              << active_w << "x" << active_h << "\n";
    delete dut;
    return 0;
}
