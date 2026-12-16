#include "Telemetry.hpp"

#include <Arduino.h>
#include <Configuration.hpp>

namespace
{
void putU16(uint8_t *out, uint16_t value)
{
    out[0] = static_cast<uint8_t>(value & 0xFFu);
    out[1] = static_cast<uint8_t>((value >> 8) & 0xFFu);
}

void putU32(uint8_t *out, uint32_t value)
{
    out[0] = static_cast<uint8_t>(value & 0xFFu);
    out[1] = static_cast<uint8_t>((value >> 8) & 0xFFu);
    out[2] = static_cast<uint8_t>((value >> 16) & 0xFFu);
    out[3] = static_cast<uint8_t>((value >> 24) & 0xFFu);
}

void putI16(uint8_t *out, int16_t value)
{
    putU16(out, static_cast<uint16_t>(value));
}
} // namespace

Telemetry::Telemetry()
{
    critical_section_init(&_lock);
    resetState();
}

Telemetry::~Telemetry()
{
    critical_section_deinit(&_lock);
}

void Telemetry::resetState()
{
    _lastSampleUs = 0;
    _started = false;
    _sequence = 0;
    _head = 0;
    _tail = 0;
    _count = 0;
    _sentInFrame = 0;
    _sentFrames = 0;
    _droppedFrames = 0;
}

void Telemetry::begin(uint16_t rateHz)
{
    if (rateHz == 0)
    {
        _periodUs = 0;
    }
    else
    {
        _periodUs = 1000000u / rateHz;
        if (_periodUs == 0)
        {
            _periodUs = 1;
        }
    }

    critical_section_enter_blocking(&_lock);
    resetState();
    critical_section_exit(&_lock);

    Serial1.setTX(TELEMETRY_TX_PIN);
    Serial1.setRX(TELEMETRY_RX_PIN);
    Serial1.begin(TELEMETRY_BAUD);
}

bool Telemetry::sampleDue(uint32_t nowUs)
{
    if (_periodUs == 0)
    {
        return false;
    }

    if (!_started)
    {
        _started = true;
        _lastSampleUs = nowUs;
        return true;
    }

    if (static_cast<uint32_t>(nowUs - _lastSampleUs) < _periodUs)
    {
        return false;
    }

    // Resynchronise to the current time rather than bursting catch-up samples
    // after a scheduling gap.
    _lastSampleUs = nowUs;
    return true;
}

bool Telemetry::enqueueFrameLocked(const uint8_t *frame)
{
    if (RING_CAPACITY - _count < FRAME_SIZE)
    {
        _droppedFrames++;
        return false;
    }

    for (size_t i = 0; i < FRAME_SIZE; i++)
    {
        _ring[_head] = frame[i];
        _head = (_head + 1u) % RING_CAPACITY;
    }
    _count += FRAME_SIZE;
    return true;
}

bool Telemetry::publish(const TelemetrySample &sample)
{
    uint8_t frame[FRAME_SIZE];

    critical_section_enter_blocking(&_lock);
    encodeFrame(frame, sample, _sequence);
    _sequence++;
    const bool queued = enqueueFrameLocked(frame);
    critical_section_exit(&_lock);

    return queued;
}

bool Telemetry::publishEvent(TelemetryEvent event, uint8_t arg,
                             uint16_t detail)
{
    const uint32_t now = time_us_32();
    uint8_t frame[FRAME_SIZE];

    critical_section_enter_blocking(&_lock);
    encodeEventFrame(frame, now, event, arg, detail, _sequence);
    _sequence++;
    const bool queued = enqueueFrameLocked(frame);
    critical_section_exit(&_lock);

    return queued;
}

void Telemetry::flush()
{
    for (;;)
    {
        uint8_t byte = 0;
        bool haveByte = false;

        critical_section_enter_blocking(&_lock);
        if (_count > 0)
        {
            byte = _ring[_tail];
            haveByte = true;
        }
        critical_section_exit(&_lock);

        if (!haveByte || Serial1.availableForWrite() <= 0)
        {
            break;
        }

        // Do not hold the telemetry lock while writing to Serial1, so an
        // event publish from the other core can never deadlock against the
        // serial driver mutex.
        const size_t written = Serial1.write(byte);
        if (written == 0)
        {
            break;
        }

        critical_section_enter_blocking(&_lock);
        _tail = (_tail + 1u) % RING_CAPACITY;
        _count--;
        if (++_sentInFrame == FRAME_SIZE)
        {
            _sentInFrame = 0;
            _sentFrames++;
        }
        critical_section_exit(&_lock);
    }
}

void Telemetry::encodeFrame(uint8_t *out, const TelemetrySample &sample,
                            uint8_t sequence)
{
    out[0] = SYNC0;
    out[1] = SYNC1;
    out[2] = FRAME_POSITION;
    out[3] = sequence;
    putU32(&out[4], sample.timeUs);
    putI16(&out[8], sample.ballX);
    putI16(&out[10], sample.ballY);
    putI16(&out[12], sample.paddle0);
    putI16(&out[14], sample.paddle1);
    out[16] = sample.state;
    out[17] = crc8(out, FRAME_SIZE - 1);
}

void Telemetry::encodeEventFrame(uint8_t *out, uint32_t timeUs,
                                 TelemetryEvent event, uint8_t arg,
                                 uint16_t detail, uint8_t sequence)
{
    for (size_t i = 0; i < FRAME_SIZE; i++)
    {
        out[i] = 0;
    }

    out[0] = SYNC0;
    out[1] = SYNC1;
    out[2] = FRAME_EVENT;
    out[3] = sequence;
    putU32(&out[4], timeUs);
    out[8] = static_cast<uint8_t>(event);
    out[9] = arg;
    putU16(&out[10], detail);
    // Bytes 12..16 are reserved and remain zero.
    out[17] = crc8(out, FRAME_SIZE - 1);
}

uint8_t Telemetry::crc8(const uint8_t *data, size_t length)
{
    uint8_t crc = 0;
    for (size_t i = 0; i < length; i++)
    {
        crc ^= data[i];
        for (uint8_t bit = 0; bit < 8; bit++)
        {
            crc = (crc & 0x80u)
                      ? static_cast<uint8_t>((crc << 1) ^ 0x07u)
                      : static_cast<uint8_t>(crc << 1);
        }
    }
    return crc;
}
