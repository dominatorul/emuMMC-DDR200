// SDBench: SD card benchmark for Horizon OS.
//
// Accuracy rules:
// - Reads and writes go straight to fsFileRead/fsFileWrite. No stdio, no
//   newlib buffering, no fsdev path translation inside the timed loop.
// - Buffers are page aligned, so FS maps them directly.
// - Timing uses the 19.2 MHz system tick and covers only the transfers
//   (plus the flush for writes). Opening and closing files are not timed.
// - Each sequential test runs three times, and the median is reported.
// - The fixture holds a unique, position-dependent pattern. A separate
//   untimed pass and every random read verify the data, so a fast but
//   corrupting link shows up as errors instead of a good score.
// - MB/s is decimal (10^6), the unit card vendors use. MiB/s is also shown.

#include <switch.h>
#include <algorithm>
#include <atomic>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>

#define BENCH_DIR "/bench"
#define FIXTURE_PATH "/bench/fixture_v2.bin"
#define WRITE_PATH "/bench/write_test.bin"
#define OLD_FIXTURE_PATH "/bench/read_fixture.bin"
#define FILES_DIR "/bench/dev_files"

constexpr u64 KiB = 1024, MiB = 1024 * KiB;
#ifdef SDBENCH_DEV
// Developer build: a short read check, then a detailed write test.
#define VERSION "1.2.3-dev"
#define LOG_PATH "sdmc:/bench/sdbench-dev.log"
constexpr u64 FixtureSize = 128 * MiB;
#else
#define VERSION "1.2.3"
#define LOG_PATH "sdmc:/bench/sdbench.log"
constexpr u64 FixtureSize = 512 * MiB;
#endif
constexpr u64 MaxChunk = 8 * MiB;
constexpr int SeqRuns = 3;
constexpr int SustainedRuns = 4;
constexpr s64 InputIntervalNs = 16'000'000;
constexpr s64 SettleNs = 250'000'000;

static std::atomic<bool> stop_requested{false};
static PadState pad;
static bool input_thread_running;
static char log_text[32768];
static size_t log_size;
static FsFileSystem *sd;
static u8 *buffer;
static u64 verify_errors, verify_bytes;

static void PollInput() {
    padUpdate(&pad);
    if (padGetButtons(&pad) & HidNpadButton_Plus)
        stop_requested.store(true, std::memory_order_relaxed);
}

static void WatchInput(void *) {
    while (!stop_requested.load(std::memory_order_relaxed)) {
        PollInput();
        svcSleepThread(InputIntervalNs);
    }
}

static bool Stopped() {
    if (!input_thread_running)
        PollInput();
    return stop_requested.load(std::memory_order_relaxed);
}

__attribute__((format(printf, 1, 2)))
static void Print(const char *format, ...) {
    va_list args, copy;
    va_start(args, format);
    va_copy(copy, args);
    vprintf(format, args);
    va_end(args);
    size_t available = sizeof(log_text) - log_size;
    int written = vsnprintf(log_text + log_size, available, format, copy);
    va_end(copy);
    if (written > 0)
        log_size += std::min(static_cast<size_t>(written), available - 1);
    consoleUpdate(NULL);
}

static bool SaveLog() {
    FILE *file = fopen(LOG_PATH, "ab");
    if (!file)
        return false;
    bool saved = fwrite(log_text, 1, log_size, file) == log_size && fflush(file) == 0;
    return fclose(file) == 0 && saved;
}

static double Seconds(u64 ticks) {
    return (double)ticks / (double)armGetSystemTickFreq();
}

static void SizeLabel(char *out, size_t n, u64 bytes) {
    if (bytes >= MiB)
        snprintf(out, n, "%llu MiB", (unsigned long long)(bytes / MiB));
    else
        snprintf(out, n, "%llu KiB", (unsigned long long)(bytes / KiB));
}

// Every 8-byte word depends on its file offset, so misplaced, stale or
// shifted data all fail the check.
static inline u64 PatternWord(u64 offset) {
    u64 x = offset ^ 0x5DB2C0DE5DB2C0DEull;
    x ^= x >> 33;
    x *= 0xFF51AFD7ED558CCDull;
    x ^= x >> 33;
    x *= 0xC4CEB9FE1A85EC53ull;
    return x ^ (x >> 33);
}

static void FillPattern(u8 *buf, u64 offset, u64 size) {
    u64 *w = reinterpret_cast<u64 *>(buf);
    for (u64 i = 0; i < size / 8; ++i)
        w[i] = PatternWord(offset + i * 8);
}

static u64 CheckPattern(const u8 *buf, u64 offset, u64 size) {
    const u64 *w = reinterpret_cast<const u64 *>(buf);
    u64 bad = 0;
    for (u64 i = 0; i < size / 8; ++i) {
        if (w[i] != PatternWord(offset + i * 8)) {
            if (verify_errors + bad == 0)
                Print("\n  first data mismatch at byte %llu\n", (unsigned long long)(offset + i * 8));
            ++bad;
        }
    }
    verify_bytes += size;
    verify_errors += bad;
    return bad;
}

static void PrintFsError(const char *what, Result rc) {
    Print("\n%s failed: 0x%08X (module %u, description %u)\n", what, rc, R_MODULE(rc), R_DESCRIPTION(rc));
}

static bool OpenFile(const char *path, u32 mode, FsFile *file) {
    char p[FS_MAX_PATH];
    snprintf(p, sizeof(p), "%s", path);
    Result rc = fsFsOpenFile(sd, p, mode, file);
    if (R_FAILED(rc)) {
        PrintFsError("open", rc);
        return false;
    }
    return true;
}

static void Settle() {
    svcSleepThread(SettleNs);
}

// Sequential read of `total` bytes in `chunk` pieces. Returns MB/s or -1.
static double ReadRun(u64 chunk, u64 total) {
    FsFile file;
    if (!OpenFile(FIXTURE_PATH, FsOpenMode_Read, &file))
        return -1.0;
    Settle();
    u64 start = armGetSystemTick();
    for (u64 off = 0; off < total; off += chunk) {
        if (Stopped()) {
            fsFileClose(&file);
            return -1.0;
        }
        u64 got = 0;
        Result rc = fsFileRead(&file, off, buffer, chunk, FsReadOption_None, &got);
        if (R_FAILED(rc) || got != chunk) {
            PrintFsError("read", rc);
            fsFileClose(&file);
            return -1.0;
        }
    }
    u64 ticks = armGetSystemTick() - start;
    fsFileClose(&file);
    return (double)total / 1e6 / Seconds(ticks);
}

static bool FixtureValid() {
    FsFile file;
    char p[FS_MAX_PATH] = FIXTURE_PATH;
    if (R_FAILED(fsFsOpenFile(sd, p, FsOpenMode_Read, &file)))
        return false;
    s64 size = 0;
    bool ok = R_SUCCEEDED(fsFileGetSize(&file, &size)) && (u64)size == FixtureSize;
    const u64 probes[] = {0, FixtureSize / 2, FixtureSize - MiB};
    for (u64 off : probes) {
        u64 got = 0;
        if (!ok || R_FAILED(fsFileRead(&file, off, buffer, MiB, FsReadOption_None, &got)) || got != MiB) {
            ok = false;
            break;
        }
        const u64 *w = reinterpret_cast<const u64 *>(buffer);
        for (u64 i = 0; i < MiB / 8 && ok; i += 4096)
            ok = w[i] == PatternWord(off + i * 8);
    }
    fsFileClose(&file);
    return ok;
}

// Test files from this and older versions. Removed before each run, so a
// stopped or crashed run never leaves stale data behind, and again at
// the end.
static void RemoveTestFiles() {
    const char *paths[] = {FIXTURE_PATH, WRITE_PATH, OLD_FIXTURE_PATH,
                           "/bench/read_fixture.tmp", "/bench/temporary.bin"};
    char p[FS_MAX_PATH];
    for (const char *path : paths) {
        snprintf(p, sizeof(p), "%s", path);
        fsFsDeleteFile(sd, p);
    }
    for (int i = 0; i < 16; ++i) {
        snprintf(p, sizeof(p), "/bench/soak_%02d.bin", i);
        fsFsDeleteFile(sd, p);
    }
    snprintf(p, sizeof(p), "%s", FILES_DIR);
    fsFsDeleteDirectoryRecursively(sd, p);
}

// The test file is written fresh every run, so each run starts from the
// same state and never reads a file left by another version.
static bool PrepareFixture() {
    RemoveTestFiles();
    Print("Writing a fresh %llu MiB test file...\n", (unsigned long long)(FixtureSize / MiB));
    char p[FS_MAX_PATH] = FIXTURE_PATH;
    Result rc = fsFsCreateFile(sd, p, FixtureSize, 0);
    if (R_FAILED(rc)) {
        PrintFsError("create test file", rc);
        return false;
    }
    FsFile file;
    if (!OpenFile(FIXTURE_PATH, FsOpenMode_Write, &file))
        return false;
    for (u64 off = 0; off < FixtureSize; off += MaxChunk) {
        if (Stopped()) {
            fsFileClose(&file);
            fsFsDeleteFile(sd, p);
            return false;
        }
        FillPattern(buffer, off, MaxChunk);
        rc = fsFileWrite(&file, off, buffer, MaxChunk, FsWriteOption_None);
        if (R_FAILED(rc)) {
            PrintFsError("write test file", rc);
            fsFileClose(&file);
            fsFsDeleteFile(sd, p);
            return false;
        }
    }
    rc = fsFileFlush(&file);
    fsFileClose(&file);
    if (R_FAILED(rc)) {
        PrintFsError("flush test file", rc);
        return false;
    }
    fsFsCommit(sd);
    if (!FixtureValid()) {
        Print("The test file did not read back correctly\n");
        return false;
    }
    return true;
}

static void PrintRate(const char *kind, u64 chunk, double mbs, double lo, double hi) {
    char label[24];
    SizeLabel(label, sizeof(label), chunk);
    Print("%-10s %-8s %7.2f MB/s %7.2f MiB/s", kind, label, mbs, mbs * 1e6 / MiB);
    if (lo >= 0.0)
        Print("   (%.1f - %.1f)", lo, hi);
    Print("\n");
}

[[maybe_unused]] static void SequentialReads() {
    Print("Sequential read, median of %d runs, MB/s range in brackets\n", SeqRuns);
    const u64 chunks[] = {8 * MiB, 4 * MiB, 2 * MiB, 1 * MiB, 512 * KiB, 256 * KiB,
                          128 * KiB, 64 * KiB, 16 * KiB, 4 * KiB};
    for (u64 chunk : chunks) {
        // Large blocks read the whole file, small blocks stop sooner so
        // the 4 KiB test does not take minutes.
        u64 total = std::min(FixtureSize, chunk * 16384);
        double r[SeqRuns];
        for (int i = 0; i < SeqRuns; ++i) {
            r[i] = ReadRun(chunk, total);
            if (r[i] < 0.0)
                return;
        }
        std::sort(r, r + SeqRuns);
        PrintRate("Seq read", chunk, r[SeqRuns / 2], r[0], r[SeqRuns - 1]);
    }
    Print("\n");
}

[[maybe_unused]] static void SustainedRead() {
    Print("Sustained read, %d x %llu MiB at 1 MiB blocks:\n ", SustainedRuns,
          (unsigned long long)(FixtureSize / MiB));
    double lo = 1e9, hi = 0.0;
    int done = 0;
    for (int i = 0; i < SustainedRuns; ++i) {
        double r = ReadRun(MiB, FixtureSize);
        if (r < 0.0)
            break;
        lo = std::min(lo, r);
        hi = std::max(hi, r);
        ++done;
        Print(" %.1f", r);
    }
    if (done)
        Print("\n  min %.1f  max %.1f MB/s, drop %.1f%%\n", lo, hi, 100.0 - lo * 100.0 / hi);
    Print("\n");
}

// Queue-depth-1 random reads at aligned offsets. Only the read calls are
// timed; each result is verified between reads.
[[maybe_unused]] static void RandomReads() {
    Print("Random read, queue depth 1, data verified\n");
    struct { u64 chunk, ops; } tests[] = {{4 * KiB, 4096}, {64 * KiB, 2048}, {512 * KiB, 512}};
    FsFile file;
    if (!OpenFile(FIXTURE_PATH, FsOpenMode_Read, &file))
        return;
    u64 rng = 0x2545F4914F6CDD1Dull;
    for (auto &t : tests) {
        Settle();
        u64 slots = FixtureSize / t.chunk, ticks = 0, done = 0, bad = 0;
        for (; done < t.ops && !Stopped(); ++done) {
            rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17;
            u64 off = (rng % slots) * t.chunk, got = 0;
            u64 start = armGetSystemTick();
            Result rc = fsFileRead(&file, off, buffer, t.chunk, FsReadOption_None, &got);
            ticks += armGetSystemTick() - start;
            if (R_FAILED(rc) || got != t.chunk) {
                PrintFsError("random read", rc);
                fsFileClose(&file);
                return;
            }
            bad += CheckPattern(buffer, off, t.chunk) != 0;
        }
        if (done < t.ops)
            break;
        double sec = Seconds(ticks);
        char label[24];
        SizeLabel(label, sizeof(label), t.chunk);
        Print("Rand read  %-8s %7.2f MB/s %8.0f IOPS  %6.3f ms avg%s\n", label,
              (double)(t.chunk * done) / 1e6 / sec, done / sec, sec * 1e3 / done,
              bad ? "  DATA ERRORS" : "");
    }
    fsFileClose(&file);
    Print("\n");
}

static void VerifyFixture() {
    Print("Verifying all %llu MiB of the test file... ", (unsigned long long)(FixtureSize / MiB));
    FsFile file;
    if (!OpenFile(FIXTURE_PATH, FsOpenMode_Read, &file))
        return;
    u64 before = verify_errors;
    for (u64 off = 0; off < FixtureSize; off += MaxChunk) {
        u64 got = 0;
        if (Stopped()) {
            fsFileClose(&file);
            return;
        }
        Result rc = fsFileRead(&file, off, buffer, MaxChunk, FsReadOption_None, &got);
        if (R_FAILED(rc) || got != MaxChunk) {
            PrintFsError("verify read", rc);
            fsFileClose(&file);
            return;
        }
        CheckPattern(buffer, off, MaxChunk);
    }
    fsFileClose(&file);
    u64 bad = verify_errors - before;
    if (bad)
        Print("%llu bad words\n\n", (unsigned long long)bad);
    else
        Print("OK\n\n");
}

// Writes a new file from empty, as a game install or copy would, and
// includes the final flush. The 8 MiB file is read back and verified.
[[maybe_unused]] static void SequentialWrites() {
    Print("Sequential write to a new file, flush included\n");
    const u64 chunks[] = {8 * MiB, 1 * MiB, 512 * KiB, 64 * KiB, 4 * KiB};
    char p[FS_MAX_PATH] = WRITE_PATH;
    for (u64 chunk : chunks) {
        u64 total = std::min(256 * MiB, chunk * 4096);
        fsFsDeleteFile(sd, p);
        Result rc = fsFsCreateFile(sd, p, 0, 0);
        FsFile file;
        if (R_FAILED(rc)) {
            PrintFsError("create write file", rc);
            return;
        }
        if (!OpenFile(WRITE_PATH, FsOpenMode_Write | FsOpenMode_Append, &file))
            return;
        Settle();
        // Writes are synchronous, so pattern generation is kept off the
        // clock by timing each write call and the flush.
        u64 ticks = 0;
        for (u64 off = 0; off < total && R_SUCCEEDED(rc); off += chunk) {
            if (Stopped()) {
                fsFileClose(&file);
                fsFsDeleteFile(sd, p);
                return;
            }
            if (off % MaxChunk == 0)
                FillPattern(buffer, off, MaxChunk);
            u64 start = armGetSystemTick();
            rc = fsFileWrite(&file, off, buffer + off % MaxChunk, chunk, FsWriteOption_None);
            ticks += armGetSystemTick() - start;
        }
        if (R_SUCCEEDED(rc)) {
            u64 start = armGetSystemTick();
            rc = fsFileFlush(&file);
            ticks += armGetSystemTick() - start;
        }
        fsFileClose(&file);
        if (R_FAILED(rc)) {
            PrintFsError("write", rc);
            fsFsDeleteFile(sd, p);
            return;
        }
        PrintRate("Seq write", chunk, (double)total / 1e6 / Seconds(ticks), -1.0, -1.0);

        if (chunk == MaxChunk && OpenFile(WRITE_PATH, FsOpenMode_Read, &file)) {
            u64 bad = 0;
            for (u64 off = 0; off < total; off += MaxChunk) {
                u64 got = 0;
                rc = fsFileRead(&file, off, buffer, MaxChunk, FsReadOption_None, &got);
                if (R_FAILED(rc) || got != MaxChunk) {
                    PrintFsError("write readback", rc);
                    break;
                }
                bad += CheckPattern(buffer, off, MaxChunk);
            }
            fsFileClose(&file);
            Print("  written data read back: %s\n", bad ? "MISMATCH" : "OK");
        }
    }
    fsFsDeleteFile(sd, p);
    Print("\n");
}

// Rewrites part of the existing test file with the same pattern, so no
// clusters are allocated. This is closer to an install, which creates its
// file at full size first. The file keeps its contents.
[[maybe_unused]] static void OverwriteInPlace() {
    Print("Sequential overwrite of the existing test file, flush included\n");
    const u64 chunks[] = {8 * MiB, 1 * MiB, 512 * KiB, 64 * KiB, 4 * KiB};
    for (u64 chunk : chunks) {
        u64 total = std::min(256 * MiB, chunk * 4096);
        FsFile file;
        if (!OpenFile(FIXTURE_PATH, FsOpenMode_Write, &file))
            return;
        Settle();
        Result rc = 0;
        u64 ticks = 0;
        for (u64 off = 0; off < total && R_SUCCEEDED(rc); off += chunk) {
            if (Stopped()) {
                fsFileClose(&file);
                return;
            }
            if (off % MaxChunk == 0)
                FillPattern(buffer, off, MaxChunk);
            u64 start = armGetSystemTick();
            rc = fsFileWrite(&file, off, buffer + off % MaxChunk, chunk, FsWriteOption_None);
            ticks += armGetSystemTick() - start;
        }
        if (R_SUCCEEDED(rc)) {
            u64 start = armGetSystemTick();
            rc = fsFileFlush(&file);
            ticks += armGetSystemTick() - start;
        }
        fsFileClose(&file);
        if (R_FAILED(rc)) {
            PrintFsError("overwrite", rc);
            return;
        }
        PrintRate("Overwrite", chunk, (double)total / 1e6 / Seconds(ticks), -1.0, -1.0);
    }
    Print("\n");
}

// Manufacturer names for the CID's MID byte, as Hekate's Nyx shows them.
static const char *CardVendor(u8 mid, const char oem[2]) {
    switch (mid) {
    case 0x00: return "Fake";
    case 0x01: return "Panasonic";
    case 0x02: return "Toshiba";
    case 0x03: return (oem[0] == 'D' && oem[1] == 'W') ? "Western Digital" : "SanDisk";
    case 0x06: return "Ritek";
    case 0x09: return "ATP";
    case 0x13: return "Kingmax";
    case 0x19: return "Dynacard";
    case 0x1A: return "Power Quotient";
    case 0x1B: return "Samsung";
    case 0x1D: return "AData";
    case 0x22: return "Kowin";
    case 0x27: return "Phison";
    case 0x28: return "Barun Electronics";
    case 0x31: return "Silicon Power";
    case 0x41: return "Kingston";
    case 0x51: return "STEC";
    case 0x5D: return "SwissBit";
    case 0x61: return "Netlist";
    case 0x63: return "Cactus";
    case 0x73: return "Bongiovi";
    case 0x74: return "Jiaelec";
    case 0x76: return "Patriot";
    case 0x82: return "Jiang Tay";
    case 0x83: return "Netcom";
    case 0x84: return "Strontium";
    case 0x9C: return (oem[0] == 'O' && oem[1] == 'S') ? "Sony" : "Barun Electronics";
    case 0x9F: return "Taishin";
    case 0xAD: return "Longsys";
    default:   return "Unknown";
    }
}

static char Printable(u8 c) { return (c >= 0x20 && c < 0x7F) ? (char)c : '?'; }

// Horizon returns the CID without its CRC byte, least significant byte
// first: byte 14 is the MID and byte 0 holds the low bits of the date.
static void PrintCardInfo(const u8 cid[16]) {
    char oem[3] = {Printable(cid[13]), Printable(cid[12]), 0};
    char name[6];
    for (int i = 0; i < 5; ++i)
        name[i] = Printable(cid[11 - i]);
    name[5] = 0;
    unsigned year = 2000 + (((cid[1] & 0xF) << 4) | (cid[0] >> 4));
    unsigned month = cid[0] & 0xF;
    Print("Card: %s (%02X) %s, OEM %s, rev %X.%X, made %02u/%04u\n",
          CardVendor(cid[14], oem), cid[14], name, oem, cid[6] >> 4, cid[6] & 0xF, month, year);
}

// ---- System information ---------------------------------------------------

static const char *ConsoleName(SetSysProductModel model) {
    switch (model) {
    case SetSysProductModel_Nx:     return "Switch V1 (Erista)";
    case SetSysProductModel_Copper: return "Switch V1 dev (Copper)";
    case SetSysProductModel_Iowa:   return "Switch V2 (Mariko)";
    case SetSysProductModel_Hoag:   return "Switch Lite (Hoag)";
    case SetSysProductModel_Calcio: return "Switch V2 dev (Calcio)";
    case SetSysProductModel_Aula:   return "Switch OLED (Aula)";
    default:                        return "unknown";
    }
}

// Clock rate in MHz, or 0 if it can't be read.
static unsigned ClockMHz(PcvModuleId id, PcvModule old_id) {
    u32 hz = 0;
    if (hosversionAtLeast(8, 0, 0)) {
        ClkrstSession session;
        if (R_SUCCEEDED(clkrstOpenSession(&session, id, 3))) {
            clkrstGetClockRate(&session, &hz);
            clkrstCloseSession(&session);
        }
    } else {
        pcvGetClockRate(old_id, &hz);
    }
    return (hz + 500000) / 1000000;
}

static void PrintClocks() {
    bool ok = hosversionAtLeast(8, 0, 0) ? R_SUCCEEDED(clkrstInitialize()) : R_SUCCEEDED(pcvInitialize());
    unsigned cpu = 0, gpu = 0, ram = 0;
    if (ok) {
        cpu = ClockMHz(PcvModuleId_CpuBus, PcvModule_CpuBus);
        gpu = ClockMHz(PcvModuleId_GPU, PcvModule_GPU);
        ram = ClockMHz(PcvModuleId_EMC, PcvModule_EMC);
        if (hosversionAtLeast(8, 0, 0))
            clkrstExit();
        else
            pcvExit();
    }
    Print("Clocks: CPU %u MHz, GPU %u MHz, RAM %u MHz\n", cpu, gpu, ram);
}

// SHA-256 of released emummc.kipm files, for builds made before the KIP
// carried its own version string.
struct KnownKip {
    const char *sha256;
    const char *name;
};
static const KnownKip KnownKips[] = {
    {"93c15b9b5640aeeda89f9e57d734d63782322e6c56bb86cca31055da096ff4cd", "emuMMC-DDR200 v1.0.0"},
    {"681a45dbc9561c0675096dd0a8ba1fab261253a38969e23049615de3c9198d53", "emuMMC-DDR200 v1.0.1"},
    {"ea76a346abc6d484d2773e7cda6cd8b9599e54ac5c92bcb863c05343a2536150", "emuMMC-DDR200 v1.0.2"},
    {"a0154fcbd43dad6ef5d076e5565ed4a8216686aeab89b3107878f33d33a63d22", "stock emuMMC (Hekate 6.5.5)"},
};

// Names the emuMMC build Hekate loads: the version string newer
// emuMMC-DDR200 builds carry, else a known release hash, else the hash.
static void PrintDriver() {
    static const char marker[] = "emuMMC-DDR200 v";
    FILE *f = fopen("sdmc:/bootloader/sys/emummc.kipm", "rb");
    if (!f) {
        Print("emuMMC driver: emummc.kipm not found\n");
        return;
    }
    size_t size = fread(buffer, 1, MaxChunk, f);
    bool whole = feof(f);
    fclose(f);
    if (!whole || size == 0) {
        Print("emuMMC driver: emummc.kipm could not be read\n");
        return;
    }
    const u8 *hit = static_cast<const u8 *>(memmem(buffer, size, marker, sizeof(marker) - 1));
    if (hit) {
        char name[64];
        size_t n = 0;
        while (n + 1 < sizeof(name) && hit + n < buffer + size && hit[n] >= 0x20 && hit[n] < 0x7F)
            name[n] = hit[n], ++n;
        name[n] = 0;
        Print("emuMMC driver: %s\n", name);
        return;
    }
    u8 digest[SHA256_HASH_SIZE];
    sha256CalculateHash(digest, buffer, size);
    char hex[SHA256_HASH_SIZE * 2 + 1];
    for (int i = 0; i < SHA256_HASH_SIZE; ++i)
        snprintf(hex + i * 2, 3, "%02x", digest[i]);
    for (const KnownKip &k : KnownKips) {
        if (strcmp(hex, k.sha256) == 0) {
            Print("emuMMC driver: %s\n", k.name);
            return;
        }
    }
    Print("emuMMC driver: unknown emummc.kipm, SHA-256 %.16s\n", hex);
}

static void PrintSystemInfo() {
    SetSysProductModel model = SetSysProductModel_Invalid;
    if (R_SUCCEEDED(setsysInitialize())) {
        setsysGetProductModel(&model);
        setsysExit();
    }
    Print("Console: %s\n", ConsoleName(model));
    PrintClocks();

    // Atmosphere's exosphere answers these spl config items.
    u64 ams = 0, emummc = 0;
    bool have_ams = false, have_emummc = false;
    if (R_SUCCEEDED(splInitialize())) {
        have_ams = R_SUCCEEDED(splGetConfig(static_cast<SplConfigItem>(65000), &ams));
        have_emummc = R_SUCCEEDED(splGetConfig(static_cast<SplConfigItem>(65007), &emummc));
        splExit();
    }
    const char *storage = !have_emummc ? "unknown" : emummc == 0 ? "sysMMC" : emummc == 1 ? "emuMMC partition" : "emuMMC file";
    if (have_ams)
        Print("Firmware: Atmosphere %u.%u.%u, %s\n", (unsigned)((ams >> 56) & 0xFF),
              (unsigned)((ams >> 48) & 0xFF), (unsigned)((ams >> 40) & 0xFF), storage);
    else
        Print("Firmware: Atmosphere unknown, %s\n", storage);
    if (have_emummc && emummc == 0)
        Print("emuMMC driver: not used (sysMMC)\n");
    else
        PrintDriver();

    AppletType type = appletGetAppletType();
    Print("Launched from: %s\n", (type == AppletType_Application || type == AppletType_SystemApplication)
                                    ? "title override" : "album applet");
}

// FNV-1a over the run's text, one line at a time with trailing spaces and
// empty lines left out, so copying the log around doesn't change it. The
// results page computes the same value to check that a log is complete and
// unedited.
static u32 LogCheck(const char *text, size_t size) {
    u32 h = 2166136261u;
    size_t start = 0;
    while (start < size) {
        size_t end = start;
        while (end < size && text[end] != '\n')
            ++end;
        size_t last = end;
        while (last > start && (text[last - 1] == ' ' || text[last - 1] == '\t' || text[last - 1] == '\r'))
            --last;
        if (last > start) {
            for (size_t i = start; i < last; ++i) {
                h ^= static_cast<u8>(text[i]);
                h *= 16777619u;
            }
            h ^= '\n';
            h *= 16777619u;
        }
        start = end + 1;
    }
    return h;
}

static void PrintHeader() {
    time_t now = time(NULL);
    struct tm *t = localtime(&now);
    char date[32] = "unknown time";
    if (t)
        strftime(date, sizeof(date), "%Y-%m-%d %H:%M:%S", t);
    u32 v = hosversionGet();
    Print("=== SDBench " VERSION " | %s | HOS %u.%u.%u ===\n", date,
          HOSVER_MAJOR(v), HOSVER_MINOR(v), HOSVER_MICRO(v));

    FsDeviceOperator op;
    if (R_SUCCEEDED(fsOpenDeviceOperator(&op))) {
        s64 user = 0, mode = -1;
        u8 cid[16] = {};
        fsDeviceOperatorGetSdCardUserAreaSize(&op, &user);
        fsDeviceOperatorGetSdCardSpeedMode(&op, &mode);
        bool have_cid = R_SUCCEEDED(fsDeviceOperatorGetSdCardCid(&op, cid, sizeof(cid), sizeof(cid)));
        Print("SD %.1f GB, FS speed mode %lld, CID ", user / 1e9, (long long)mode);
        for (int i = 0; have_cid && i < 16; ++i)
            Print("%02X", cid[i]);
        Print("\n");
        if (have_cid)
            PrintCardInfo(cid);
        fsDeviceOperatorClose(&op);
    }
    PrintSystemInfo();
    s64 free_space = 0;
    char root[FS_MAX_PATH] = "/";
    fsFsGetFreeSpace(sd, root, &free_space);
    Print("Free %.1f GB. MB/s = 10^6 bytes/s.\n\n", free_space / 1e9);
}


#ifdef SDBENCH_DEV
// ---- Developer write tests -------------------------------------------------

constexpr int MaxCalls = 8192;
static u64 call_ticks[MaxCalls];

struct WriteResult {
    double mbs, flush_ms, med_ms, p99_ms, max_ms;
    bool ok;
};

static double TicksMs(u64 t) { return Seconds(t) * 1e3; }

// Writes `total` bytes in `chunk` calls at `start_off` of an open file,
// timing each call and the flush separately.
static WriteResult TimedWrites(FsFile *file, u64 start_off, u64 chunk, u64 total) {
    WriteResult r{};
    Settle();
    u64 calls = 0, ticks = 0;
    Result rc = 0;
    for (u64 off = 0; off < total && R_SUCCEEDED(rc); off += chunk) {
        if (Stopped())
            return r;
        u64 at = start_off + off;
        if (off % MaxChunk == 0)
            FillPattern(buffer, at - at % MaxChunk, MaxChunk);
        u64 begin = armGetSystemTick();
        rc = fsFileWrite(file, at, buffer + at % MaxChunk, chunk, FsWriteOption_None);
        u64 t = armGetSystemTick() - begin;
        ticks += t;
        if (calls < MaxCalls)
            call_ticks[calls] = t;
        ++calls;
    }
    if (R_FAILED(rc)) {
        PrintFsError("write", rc);
        return r;
    }
    u64 begin = armGetSystemTick();
    rc = fsFileFlush(file);
    u64 flush = armGetSystemTick() - begin;
    if (R_FAILED(rc)) {
        PrintFsError("flush", rc);
        return r;
    }
    u64 n = std::min<u64>(calls, MaxCalls);
    std::sort(call_ticks, call_ticks + n);
    r.mbs = (double)total / 1e6 / Seconds(ticks + flush);
    r.flush_ms = TicksMs(flush);
    r.med_ms = TicksMs(call_ticks[n / 2]);
    r.p99_ms = TicksMs(call_ticks[std::min(n - 1, n * 99 / 100)]);
    r.max_ms = TicksMs(call_ticks[n - 1]);
    r.ok = true;
    return r;
}

static void PrintWrite(const char *kind, u64 chunk, const WriteResult &r) {
    char label[24];
    SizeLabel(label, sizeof(label), chunk);
    Print("%-9s %-8s %7.2f MB/s  call med %6.2f p99 %6.2f max %7.2f ms  flush %6.2f ms\n",
          kind, label, r.mbs, r.med_ms, r.p99_ms, r.max_ms, r.flush_ms);
}

static const u64 DevChunks[] = {8 * MiB, 1 * MiB, 128 * KiB, 32 * KiB, 4 * KiB};

static u64 DevTotal(u64 chunk) {
    // At most about 4 seconds per size at today's speeds.
    return std::min(32 * MiB, chunk * 512);
}

// One read pass over the test file, to catch a read regression.
static void DevRead() {
    double r = ReadRun(MiB, FixtureSize);
    if (r >= 0.0)
        PrintRate("Seq read", MiB, r, -1.0, -1.0);
    Print("\n");
}

static bool VerifyFile(const char *path, u64 total) {
    FsFile file;
    if (!OpenFile(path, FsOpenMode_Read, &file))
        return false;
    u64 bad = 0;
    for (u64 off = 0; off < total; off += MaxChunk) {
        u64 n = std::min(MaxChunk, total - off), got = 0;
        Result rc = fsFileRead(&file, off, buffer, n, FsReadOption_None, &got);
        if (R_FAILED(rc) || got != n) {
            PrintFsError("readback", rc);
            fsFileClose(&file);
            return false;
        }
        bad += CheckPattern(buffer, off, n);
    }
    fsFileClose(&file);
    return bad == 0;
}

static void DevNewFileWrites() {
    Print("Write to a new file (allocates clusters), flush included\n");
    char p[FS_MAX_PATH] = WRITE_PATH;
    bool all_ok = true;
    for (u64 chunk : DevChunks) {
        u64 total = DevTotal(chunk);
        fsFsDeleteFile(sd, p);
        if (R_FAILED(fsFsCreateFile(sd, p, 0, 0)))
            return;
        FsFile file;
        if (!OpenFile(WRITE_PATH, FsOpenMode_Write | FsOpenMode_Append, &file))
            return;
        WriteResult r = TimedWrites(&file, 0, chunk, total);
        fsFileClose(&file);
        if (!r.ok)
            return;
        PrintWrite("New file", chunk, r);
        all_ok &= VerifyFile(WRITE_PATH, total);
    }
    fsFsDeleteFile(sd, p);
    Print("  all new-file data read back: %s\n\n", all_ok ? "OK" : "MISMATCH");
}

static void DevOverwrites() {
    Print("Overwrite of the existing test file (no allocation), flush included\n");
    for (u64 chunk : DevChunks) {
        FsFile file;
        if (!OpenFile(FIXTURE_PATH, FsOpenMode_Write, &file))
            return;
        WriteResult r = TimedWrites(&file, 0, chunk, DevTotal(chunk));
        fsFileClose(&file);
        if (!r.ok)
            return;
        PrintWrite("Overwrite", chunk, r);
    }
    Print("\n");
}

// Queue-depth-1 random overwrites inside the test file, like save data.
static void DevRandomWrites() {
    Print("Random overwrite, queue depth 1, flush at the end\n");
    struct { u64 chunk, ops; } tests[] = {{4 * KiB, 512}, {64 * KiB, 256}};
    u64 rng = 0x9E3779B97F4A7C15ull;
    for (auto &t : tests) {
        FsFile file;
        if (!OpenFile(FIXTURE_PATH, FsOpenMode_Write, &file))
            return;
        Settle();
        u64 slots = FixtureSize / t.chunk, ticks = 0, done = 0;
        Result rc = 0;
        for (; done < t.ops && R_SUCCEEDED(rc); ++done) {
            if (Stopped()) {
                fsFileClose(&file);
                return;
            }
            rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17;
            u64 off = (rng % slots) * t.chunk;
            FillPattern(buffer, off, t.chunk);
            u64 begin = armGetSystemTick();
            rc = fsFileWrite(&file, off, buffer, t.chunk, FsWriteOption_None);
            u64 dt = armGetSystemTick() - begin;
            ticks += dt;
            call_ticks[done] = dt;
        }
        u64 begin = armGetSystemTick();
        if (R_SUCCEEDED(rc))
            rc = fsFileFlush(&file);
        u64 flush = armGetSystemTick() - begin;
        fsFileClose(&file);
        if (R_FAILED(rc)) {
            PrintFsError("random write", rc);
            return;
        }
        std::sort(call_ticks, call_ticks + done);
        double sec = Seconds(ticks + flush);
        char label[24];
        SizeLabel(label, sizeof(label), t.chunk);
        Print("Rand write %-8s %7.2f MB/s %7.0f IOPS  call med %6.2f p99 %6.2f max %7.2f ms  flush %6.2f ms\n",
              label, (double)(t.chunk * done) / 1e6 / sec, done / sec,
              TicksMs(call_ticks[done / 2]), TicksMs(call_ticks[done * 99 / 100]),
              TicksMs(call_ticks[done - 1]), TicksMs(flush));
    }
    Print("\n");
}

// One long write, reported per 64 MiB, to see whether the card slows once
// its fast write area fills.
static void DevSustainedWrite() {
    constexpr u64 Total = 256 * MiB, Segment = 32 * MiB;
    Print("Sustained write, %llu MiB new file at 8 MiB, MB/s per %llu MiB:\n ",
          (unsigned long long)(Total / MiB), (unsigned long long)(Segment / MiB));
    char p[FS_MAX_PATH] = WRITE_PATH;
    fsFsDeleteFile(sd, p);
    if (R_FAILED(fsFsCreateFile(sd, p, 0, 0)))
        return;
    FsFile file;
    if (!OpenFile(WRITE_PATH, FsOpenMode_Write | FsOpenMode_Append, &file))
        return;
    Settle();
    double lo = 1e9, hi = 0.0;
    for (u64 seg = 0; seg < Total; seg += Segment) {
        u64 ticks = 0;
        Result rc = 0;
        for (u64 off = seg; off < seg + Segment && R_SUCCEEDED(rc); off += MaxChunk) {
            if (Stopped()) {
                fsFileClose(&file);
                fsFsDeleteFile(sd, p);
                return;
            }
            FillPattern(buffer, off, MaxChunk);
            u64 begin = armGetSystemTick();
            rc = fsFileWrite(&file, off, buffer, MaxChunk, FsWriteOption_None);
            ticks += armGetSystemTick() - begin;
        }
        if (R_FAILED(rc)) {
            PrintFsError("sustained write", rc);
            break;
        }
        double r = (double)Segment / 1e6 / Seconds(ticks);
        lo = std::min(lo, r);
        hi = std::max(hi, r);
        Print(" %.1f", r);
    }
    fsFileFlush(&file);
    fsFileClose(&file);
    bool ok = VerifyFile(WRITE_PATH, Total);
    fsFsDeleteFile(sd, p);
    Print("\n  min %.1f  max %.1f MB/s, data %s\n\n", lo, hi, ok ? "OK" : "MISMATCH");
}

// Many small files, as an install or a save backup creates them.
static void DevSmallFiles() {
    constexpr int Files = 128;
    constexpr u64 Size = 64 * KiB;
    Print("Small files: %d x %llu KiB, create + write + flush each\n", Files,
          (unsigned long long)(Size / KiB));
    char dir[FS_MAX_PATH] = FILES_DIR;
    fsFsDeleteDirectoryRecursively(sd, dir);
    if (R_FAILED(fsFsCreateDirectory(sd, dir)))
        return;
    FillPattern(buffer, 0, Size);
    Settle();
    u64 start = armGetSystemTick();
    int done = 0;
    for (; done < Files && !Stopped(); ++done) {
        char p[FS_MAX_PATH];
        snprintf(p, sizeof(p), FILES_DIR "/f%03d.bin", done);
        FsFile file;
        if (R_FAILED(fsFsCreateFile(sd, p, Size, 0)) ||
            R_FAILED(fsFsOpenFile(sd, p, FsOpenMode_Write, &file)))
            break;
        Result rc = fsFileWrite(&file, 0, buffer, Size, FsWriteOption_Flush);
        fsFileClose(&file);
        if (R_FAILED(rc))
            break;
    }
    fsFsCommit(sd);
    double sec = Seconds(armGetSystemTick() - start);
    if (done)
        Print("  %d files in %.2f s: %.1f files/s, %.2f MB/s\n\n", done, sec, done / sec,
              (double)(done * Size) / 1e6 / sec);
    fsFsDeleteDirectoryRecursively(sd, dir);
}

static void RunBenchmarks() {
    char dir[FS_MAX_PATH] = BENCH_DIR;
    fsFsCreateDirectory(sd, dir);
    PrintHeader();
    u64 start = armGetSystemTick();
    if (!PrepareFixture()) {
        if (!Stopped())
            Print("Could not prepare the test file\n\n");
        return;
    }
    Print("Test file written in %.2f s (%.2f MB/s incl. create)\n\n", Seconds(armGetSystemTick() - start),
          FixtureSize / 1e6 / Seconds(armGetSystemTick() - start));
    DevRead();
    if (!Stopped()) DevNewFileWrites();
    if (!Stopped()) DevOverwrites();
    if (!Stopped()) DevRandomWrites();
    if (!Stopped()) VerifyFixture();
    if (!Stopped()) DevSustainedWrite();
    if (!Stopped()) DevSmallFiles();
    if (verify_bytes)
        Print("Data check: %.1f MiB verified, %llu bad words%s\n", verify_bytes / (double)MiB,
              (unsigned long long)verify_errors, verify_errors ? "  <-- CORRUPTION" : "");
    Print("Total time %.1f s\n", Seconds(armGetSystemTick() - start));
}
#else
static void RunBenchmarks() {
    char dir[FS_MAX_PATH] = BENCH_DIR;
    fsFsCreateDirectory(sd, dir);
    PrintHeader();
    if (!PrepareFixture()) {
        if (!Stopped())
            Print("Could not prepare the test file\n\n");
        return;
    }
    SequentialReads();
    if (!Stopped()) SustainedRead();
    if (!Stopped()) RandomReads();
    if (!Stopped()) VerifyFixture();
    if (!Stopped()) SequentialWrites();
    if (!Stopped()) OverwriteInPlace();
    if (!Stopped()) VerifyFixture();
    if (verify_bytes)
        Print("Data check: %.1f MiB verified, %llu bad words%s\n", verify_bytes / (double)MiB,
              (unsigned long long)verify_errors, verify_errors ? "  <-- CORRUPTION" : "");
}
#endif

int main() {
    consoleInit(NULL);
    padConfigureInput(1, HidNpadStyleSet_NpadStandard);
    padInitializeDefault(&pad);
    Thread input_thread;
    if (R_SUCCEEDED(threadCreate(&input_thread, WatchInput, nullptr, nullptr, 0x4000, 0x30, -2))) {
        input_thread_running = R_SUCCEEDED(threadStart(&input_thread));
        if (!input_thread_running)
            threadClose(&input_thread);
    }
    printf("Press + to stop, save the log and exit.\n\n");
    consoleUpdate(NULL);

    sd = fsdevGetDeviceFileSystem("sdmc");
    buffer = static_cast<u8 *>(aligned_alloc(0x1000, MaxChunk));
    if (!sd || !buffer)
        Print("No SD file system or no memory for the %llu MiB buffer\n", (unsigned long long)(MaxChunk / MiB));
    else {
        RunBenchmarks();
        RemoveTestFiles();
    }

    bool stopped = Stopped();
    if (stopped) {
        Print("Stopped with +.\n\n");
    } else {
        Print("Done.\n");
        u32 check = LogCheck(log_text, log_size);
        Print("Log check: %08X\n\n", (unsigned)check);
    }
    printf(SaveLog() ? "Log saved to /bench/sdbench.log\n" : "Could not save /bench/sdbench.log\n");
    if (!stopped)
        printf("Press + to exit.\n");
    consoleUpdate(NULL);

    while (!Stopped() && appletMainLoop())
        svcSleepThread(InputIntervalNs);
    stop_requested.store(true, std::memory_order_relaxed);
    if (input_thread_running) {
        threadWaitForExit(&input_thread);
        threadClose(&input_thread);
    }
    free(buffer);
    consoleExit(NULL);
    return 0;
}
