#include "TxQueue.h"
#include <cassert>
#include <cstdio>

static unsigned frames;
static nv1::TxQueue queue;
static void check(const uint8_t *p) {
    assert(p[2] == 2 && queue.pushPacket(p));
}

extern "C" void esp_receive(const uint8_t *frame, uint32_t ms) {
    static nv1::Receiver receiver(true, 0, check);
    if (!frames) {
        uint8_t bad[nv1::shortSize];
        memcpy(bad, frame, sizeof bad);
        bad[8] ^= 1;
        receiver.feed(bad, sizeof bad, ms);
        assert(receiver.rejected == 1 && !queue.size());
    }
    for (unsigned i = 0; i < nv1::shortSize; ++i) receiver.feed(frame + i, 1, ms);
    receiver.idle(ms + 6);
    assert(queue.size() == 1 && queue.remaining() == nv1::shortSize);
    assert(!memcmp(queue.data(), frame, nv1::shortSize));
    FILE *file = std::fopen("nv2-test.bin", frames ? "ab" : "wb");
    assert(file && std::fwrite(queue.data(), 1, 7, file) == 7);
    assert(queue.consume(7) == 0 && queue.remaining() == 17);
    assert(std::fwrite(queue.data(), 1, 17, file) == 17);
    assert(queue.consume(17) == 1 && !queue.size());
    std::fclose(file);
    ++frames;
    assert(receiver.compact == frames && !receiver.legacy);
    if (ms == 800) {
        assert(frames == 6);
        std::puts("PASS: 6 unchanged NV2 frames, 144 TCP bytes including CRC, partial writes");
    }
}
