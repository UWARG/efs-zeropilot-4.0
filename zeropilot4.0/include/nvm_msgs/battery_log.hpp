#pragma once

#include "nvm_flash_message.hpp"

class BatteryLog : public AbstractMessage {
public:
	uint16_t voltage;
	uint16_t current;
	uint16_t power;

	enum : uint16_t { PACKED_SIZE = sizeof(uint16_t) * 3 };

	BatteryLog(uint32_t id, uint16_t voltage, uint16_t current, uint16_t power)
		: AbstractMessage(id, MessageType::BATTERY_LOG), voltage(voltage), current(current), power(power) {}

	inline int unpack(const uint8_t* data, uint16_t len) override {
		if (len < PACKED_SIZE) return -1;

		const uint8_t *p = data;
		voltage = nvm_msgs::readBE<uint16_t>(p);
		current = nvm_msgs::readBE<uint16_t>(p);
		power = nvm_msgs::readBE<uint16_t>(p);

		return 0;
	}
	inline int pack(uint8_t* data, uint16_t& len) override {
		memset(data, 0xFF, PACKED_SIZE);
		uint8_t *p = data;

		nvm_msgs::writeBE(p, voltage);
		nvm_msgs::writeBE(p, current);
		nvm_msgs::writeBE(p, power);

		len = static_cast<uint16_t>(p - data);

		return 0;
	}

	inline uint16_t packed_size() const override { return PACKED_SIZE; };
};
