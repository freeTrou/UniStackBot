#include "sp_latest/spsc_exchange_buffer.hpp"
#include "sp_ring/sp_ring.hpp"
#include <algorithm>
#include <cassert>
#include <cstdio>
#include <thread>
#include <vector>

struct Slot {
	unsigned seq{};
	std::vector<unsigned> values;
	void write(unsigned n) {
		seq = n;
		std::fill(values.begin(), values.end(), n);
	}
	void check() const {
		for (auto x : values) assert(x == seq);
	}
};

int main()
{
	using namespace unistackbot_common;
	SpscSlotExchange<Slot> latest;
	SpscSlotQueue<Slot> fifo;
	auto init = [](Slot & s) { s.values.resize(60); };
	latest.init(init);
	assert(!latest.takeSlot());
	try { fifo.init(0, init); assert(false); } catch (const std::invalid_argument &) {}
	fifo.init(1, init);
	fifo.tryReserveWrite()->write(1);
	fifo.commitWrite();
	assert(!fifo.tryReserveWrite() && fifo.size() == 1);
	fifo.reset();
	assert(!fifo.peekRead());
	fifo.init(7, init);
	constexpr unsigned count = 100000;
	std::thread writer([&] {
		for (unsigned n = 1; n <= count; ++n) {
			latest.writeSlot().write(n);
			latest.publishSlot();
			Slot * slot;
			while (!(slot = fifo.tryReserveWrite())) std::this_thread::yield();
			slot->write(n);
			fifo.commitWrite();
		}
	});
	unsigned last = 0;
	for (unsigned n = 1; n <= count; ++n) {
		const Slot * slot;
		while (!(slot = fifo.peekRead())) std::this_thread::yield();
		assert(slot->seq == n);
		slot->check();
		fifo.consumeRead();
		if (auto frame = latest.takeSlot()) {
			frame->check();
			assert(frame->seq > last);
			last = frame->seq;
		}
	}
	writer.join();
	assert(last == count && !latest.takeSlot() && !fifo.size() && fifo.capacity() == 7);
	std::puts("PASS composite latest + FIFO 100000 frames");
}
