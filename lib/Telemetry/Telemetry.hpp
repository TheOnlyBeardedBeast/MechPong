#pragma once

#include <stddef.h>
#include <stdint.h>
#include <pico/critical_section.h>

/// @brief Gameplay events carried in telemetry event frames.
enum class TelemetryEvent : uint8_t
{
    PaddleHit = 0x01,
    WallBounce = 0x02,
    Goal = 0x03,
    StateChanged = 0x04,
    Serve = 0x05,
    MatchEnd = 0x06,
};

/// @brief Position sample captured from the game.
struct TelemetrySample
{
    uint32_t timeUs = 0;
    int16_t ballX = 0;
    int16_t ballY = 0;
    int16_t paddle0 = 0;
    int16_t paddle1 = 0;
    uint8_t state = 0;
};

/// @brief Non-blocking binary position and event telemetry over Serial2 (UART1).
///
/// Frames are fixed-size, little-endian packets. Position frames (type 0x01)
/// carry a timestamp, the ball X/Y positions (microsteps), both paddle
/// positions (microsteps) and the current GameState. Event frames (type 0x02)
/// carry a timestamp, an event code, an 8-bit argument and a 16-bit detail.
///
/// Samples may be published from core 0 (gameplay events) and core 1
/// (position sampling); ring and sequence state are guarded by a critical
/// section. Frames are drained to Serial2 only while
/// Serial2.availableForWrite() reports room, so an output stall drops frames
/// instead of blocking the caller. The sequence byte increments for every
/// publish attempt of either frame type, including dropped ones, so receivers
/// can spot gaps.
class Telemetry
{
public:
    static constexpr uint8_t SYNC0 = 0xA5;
    static constexpr uint8_t SYNC1 = 0x5A;
    static constexpr uint8_t FRAME_POSITION = 0x01;
    static constexpr uint8_t FRAME_EVENT = 0x02;
    static constexpr size_t FRAME_SIZE = 18;
    static constexpr size_t RING_CAPACITY = 128;

    Telemetry();
    ~Telemetry();

    Telemetry(const Telemetry &) = delete;
    Telemetry &operator=(const Telemetry &) = delete;

    /// @brief Configure Serial2 (UART1, GP42 TX / GP41 RX) and reset the stream.
    void begin(uint16_t rateHz);

    /// @brief Returns true when the next sample should be captured at nowUs.
    ///
    /// The first call always returns true. Long stalls resynchronise to nowUs
    /// instead of emitting a burst of catch-up samples.
    bool sampleDue(uint32_t nowUs);

    /// @brief Encode and queue one position sample. False when ring is full.
    bool publish(const TelemetrySample &sample);

    /// @brief Encode and queue one gameplay event timestamped at call time.
    ///
    /// PaddleHit: arg = paddle index (0 or 1), detail = outgoing shot angle in
    /// degrees. WallBounce: arg = wall (0 for Y=0, 1 for Y=gameplayAreaY),
    /// detail = ball X position in microsteps. Goal: arg = scoring player
    /// (0 or 1), detail = packed scores (P1 in low byte, P2 in high byte).
    /// StateChanged: arg = new GameState, detail = previous GameState.
    /// Serve: arg = server (0 or 1), detail = launch angle in degrees.
    /// MatchEnd: arg = winning player (0 or 1), detail = final packed scores.
    bool publishEvent(TelemetryEvent event, uint8_t arg = 0,
                      uint16_t detail = 0);

    /// @brief Write queued bytes to Serial2 without blocking.
    void flush();

    uint32_t sentFrames() const { return _sentFrames; }
    uint32_t droppedFrames() const { return _droppedFrames; }
    size_t pendingBytes() const { return _count; }

    /// @brief Encode a position frame into out (must be FRAME_SIZE bytes).
    static void encodeFrame(uint8_t *out, const TelemetrySample &sample,
                            uint8_t sequence);

    /// @brief Encode an event frame into out (must be FRAME_SIZE bytes).
    static void encodeEventFrame(uint8_t *out, uint32_t timeUs,
                                 TelemetryEvent event, uint8_t arg,
                                 uint16_t detail, uint8_t sequence);

    /// @brief CRC-8 (polynomial 0x07, initial value 0x00).
    static uint8_t crc8(const uint8_t *data, size_t length);

private:
    void resetState();
    bool enqueueFrameLocked(const uint8_t *frame);

    critical_section_t _lock;
    uint32_t _periodUs = 0;
    uint32_t _lastSampleUs = 0;
    bool _started = false;
    uint8_t _sequence = 0;

    uint8_t _ring[RING_CAPACITY] = {};
    size_t _head = 0;
    size_t _tail = 0;
    size_t _count = 0;
    size_t _sentInFrame = 0;
    uint32_t _sentFrames = 0;
    uint32_t _droppedFrames = 0;
};
