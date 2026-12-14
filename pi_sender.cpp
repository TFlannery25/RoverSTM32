// pi_sender.cpp — send PiLink velocity-command (0x10) frames to the STM32
// directly from Windows, no Pi needed. Companion to pi_reader.cpp (which
// reads IMU/Wheels frames the STM32 sends); this one writes Drive-command
// frames the other direction, so the STM32 receive path
// (PiLink::uartRxTask / PiLink::getDriveCommand) can be bench-tested without
// ROS or the Pi in the loop.
//
// The CRC and frame-building logic here were checked host-side (byte-for-
// byte against the three canonical test vectors) before being put in this
// file.
//
// Build (MSVC):   cl pi_sender.cpp
// Build (MinGW):  g++ pi_sender.cpp -o pi_sender.exe
//
// Usage:
//   pi_sender.exe COM5 vectors
//       Sends the three canonical test vectors, once each, two seconds
//       apart, printing the exact bytes as they go out. Compare against
//       PiLink::driveSeq_ / driveFlags_ / driveLeft_ / driveRight_ (or
//       getDriveCommand()) in Live Expressions on the STM32 to confirm the
//       decode matches:
//         vector 1: seq=1 flags=0x01 (enabled) left=+200 right=+200
//         vector 2: seq=2 flags=0x01 (enabled) left=-200 right=+200
//         vector 3: seq=3 flags=0x00 (brake)   left=0    right=0
//
//   pi_sender.exe COM5 drive <left_cps> <right_cps> [duration_s]
//       Sends enabled=1 frames at 20 Hz with the given per-side targets, in
//       real counts/s (this tool converts to the wire's 0.1-counts/s i16,
//       with the same rounding/clamping the real Pi bridge is specified to
//       do). seq increments every frame, wrapping at 256. Runs until
//       Ctrl+C, or for duration_s seconds if given (omit or 0 = until
//       Ctrl+C).
//
//   pi_sender.exe COM5 brake [duration_s]
//       Sends enabled=0 (brake) frames at 20 Hz, targets 0. Same duration
//       rule as above.
//
// To test the 250 ms command-timeout / STBY behavior: run `drive` or
// `brake` for a bit, then Ctrl+C and watch the firmware. Stopping the
// stream *is* the test — no separate mode needed.

#include <windows.h>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <cmath>

static constexpr uint8_t  SYNC            = 0xA5;
static constexpr uint8_t  MSG_DRIVE       = 0x10;
static constexpr size_t   DRIVE_PAYLOAD   = 6;   // seq+flags+left+right
static constexpr size_t   DRIVE_FRAME_LEN = 3 + DRIVE_PAYLOAD + 2;  // 11

static volatile bool g_running = true;

static BOOL WINAPI ctrlHandler(DWORD ctrlType) {
    if (ctrlType == CTRL_C_EVENT || ctrlType == CTRL_BREAK_EVENT) {
        g_running = false;
        return TRUE;
    }
    return FALSE;
}

static uint16_t crc16CcittFalse(const uint8_t* data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= static_cast<uint16_t>(data[i]) << 8;
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021)
                                 : static_cast<uint16_t>(crc << 1);
        }
    }
    return crc;
}

// Builds an 11-byte 0x10 frame into out[] (must hold DRIVE_FRAME_LEN bytes)
// and returns the frame length. leftTarget/rightTarget are already in the
// wire's signed 0.1-counts/s i16 units — see cpsToWireUnits() for the
// real-units conversion used by "drive" mode.
static size_t buildDriveFrame(uint8_t* out, uint8_t seq, uint8_t flags,
                               int16_t leftTarget, int16_t rightTarget) {
    size_t f = 0;
    out[f++] = SYNC;
    out[f++] = MSG_DRIVE;
    out[f++] = static_cast<uint8_t>(DRIVE_PAYLOAD);
    out[f++] = seq;
    out[f++] = flags;
    std::memcpy(&out[f], &leftTarget, 2);  f += 2;
    std::memcpy(&out[f], &rightTarget, 2); f += 2;

    uint16_t crc = crc16CcittFalse(&out[1], 2 + DRIVE_PAYLOAD);  // type+len+payload
    out[f++] = crc & 0xFF;
    out[f++] = (crc >> 8) & 0xFF;
    return f;  // 11
}

// Converts real counts/s to the wire's signed 0.1-counts/s i16, rounding to
// nearest and clamping to the i16 range the same way the real Pi bridge is
// specified to.
static int16_t cpsToWireUnits(double cps) {
    double units = cps * 10.0;
    if (units > 32767.0)  units = 32767.0;
    if (units < -32768.0) units = -32768.0;
    return static_cast<int16_t>(std::lround(units));
}

static void printFrame(const char* label, const uint8_t* frame, size_t len) {
    printf("%-10s", label);
    for (size_t i = 0; i < len; i++) printf(" %02X", frame[i]);
    printf("\n");
}

int main(int argc, char** argv) {
    if (argc < 3) {
        fprintf(stderr,
            "Usage:\n"
            "  %s COM5 vectors\n"
            "  %s COM5 drive <left_cps> <right_cps> [duration_s]\n"
            "  %s COM5 brake [duration_s]\n",
            argv[0], argv[0], argv[0]);
        return 1;
    }

    std::string portPath = std::string("\\\\.\\") + argv[1];
    HANDLE hSerial = CreateFileA(portPath.c_str(), GENERIC_READ | GENERIC_WRITE,
                                  0, NULL, OPEN_EXISTING, 0, NULL);
    if (hSerial == INVALID_HANDLE_VALUE) {
        fprintf(stderr, "Failed to open %s (error %lu)\n", argv[1], GetLastError());
        return 1;
    }

    DCB dcb = {};
    dcb.DCBlength = sizeof(dcb);
    if (!GetCommState(hSerial, &dcb)) { fprintf(stderr, "GetCommState failed\n"); return 1; }
    dcb.BaudRate = CBR_115200;
    dcb.ByteSize = 8;
    dcb.Parity   = NOPARITY;
    dcb.StopBits = ONESTOPBIT;
    if (!SetCommState(hSerial, &dcb)) { fprintf(stderr, "SetCommState failed\n"); return 1; }

    COMMTIMEOUTS timeouts = {};
    timeouts.ReadIntervalTimeout         = 50;
    timeouts.ReadTotalTimeoutConstant    = 50;
    timeouts.ReadTotalTimeoutMultiplier  = 10;
    timeouts.WriteTotalTimeoutConstant   = 100;
    timeouts.WriteTotalTimeoutMultiplier = 10;
    SetCommTimeouts(hSerial, &timeouts);
    PurgeComm(hSerial, PURGE_RXCLEAR | PURGE_TXCLEAR);

    SetConsoleCtrlHandler(ctrlHandler, TRUE);

    std::string mode = argv[2];
    uint8_t seq = 0;

    if (mode == "vectors") {
        struct Vec { const char* label; uint8_t seq, flags; int16_t left, right; };
        Vec vecs[] = {
            {"vector 1", 1, 0x01,  200,  200},
            {"vector 2", 2, 0x01, -200,  200},
            {"vector 3", 3, 0x00,    0,    0},
        };
        for (auto& v : vecs) {
            uint8_t frame[DRIVE_FRAME_LEN];
            size_t len = buildDriveFrame(frame, v.seq, v.flags, v.left, v.right);
            DWORD written = 0;
            WriteFile(hSerial, frame, (DWORD)len, &written, NULL);
            printFrame(v.label, frame, len);
            Sleep(2000);
        }
        printf("Done. Check PiLink::driveSeq_/driveFlags_/driveLeft_/driveRight_ "
               "(or getDriveCommand()) on the STM32 against these three.\n");

    } else if (mode == "drive" || mode == "brake") {
        bool enabled = (mode == "drive");
        double leftCps = 0.0, rightCps = 0.0;
        double durationS = 0.0;  // 0 = until Ctrl+C

        if (enabled) {
            if (argc < 5) {
                fprintf(stderr, "drive mode needs: pi_sender.exe COM5 drive <left_cps> <right_cps> [duration_s]\n");
                CloseHandle(hSerial);
                return 1;
            }
            leftCps  = atof(argv[3]);
            rightCps = atof(argv[4]);
            if (argc >= 6) durationS = atof(argv[5]);
        } else {
            if (argc >= 4) durationS = atof(argv[3]);
        }

        int16_t leftUnits  = enabled ? cpsToWireUnits(leftCps)  : 0;
        int16_t rightUnits = enabled ? cpsToWireUnits(rightCps) : 0;
        uint8_t flags = enabled ? 0x01 : 0x00;

        printf("Sending %s at 20 Hz. Ctrl+C to stop%s.\n",
               enabled ? "drive" : "brake",
               durationS > 0 ? " (or when the duration elapses)" : "");
        if (enabled) {
            printf("  left=%.1f cps (wire %d)   right=%.1f cps (wire %d)\n",
                   leftCps, (int)leftUnits, rightCps, (int)rightUnits);
        }

        DWORD startTick = GetTickCount();
        while (g_running) {
            uint8_t frame[DRIVE_FRAME_LEN];
            size_t len = buildDriveFrame(frame, seq, flags, leftUnits, rightUnits);
            DWORD written = 0;
            WriteFile(hSerial, frame, (DWORD)len, &written, NULL);

            if (seq % 20 == 0) {  // print roughly once a second, not every frame
                char label[16];
                snprintf(label, sizeof(label), "seq=%3u", seq);
                printFrame(label, frame, len);
            }
            seq++;

            if (durationS > 0 && (GetTickCount() - startTick) >= (DWORD)(durationS * 1000)) break;
            Sleep(50);  // 20 Hz
        }
        printf("Stopped sending (seq reached %u). Watch the firmware's "
               "250 ms timeout/STBY behavior now.\n", seq);

    } else {
        fprintf(stderr, "Unknown mode '%s'\n", mode.c_str());
        CloseHandle(hSerial);
        return 1;
    }

    CloseHandle(hSerial);
    return 0;
}