// Nvm_Flash_Message.hpp
#pragma once
#include <cstdint>
#include <cstring>
#include <cstddef>

namespace nvm_msgs {
template<typename T>
inline T readBE(const uint8_t*& p) {
	T val = 0;
	for (std::size_t i = 0; i < sizeof(T); i++)
		val = (val << 8) | *p++;
	return val;
}
template<typename T>
inline void writeBE(uint8_t*& p, T val) {
	for (int i = (sizeof(T) - 1) * 8; i >= 0; i -= 8)
		*p++ = (val >> i) & 0xFF;
}
}

enum class MessageType {
	BATTERY_LOG
};

class AbstractMessage {
public:
	uint32_t id;
	MessageType type;

	AbstractMessage(uint32_t id, MessageType type) : id(id), type(type) {}
	virtual ~AbstractMessage() = default;

	virtual int unpack(const uint8_t* data, uint16_t len) = 0;
	virtual int pack(uint8_t* data, uint16_t& len) = 0;

	virtual uint16_t packed_size() const = 0;
};
