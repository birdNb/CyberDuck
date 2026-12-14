#pragma once

#include <cstdint>

namespace wheel {

// 混合轮速(0x1C)+位置(0x1F)+状态(0x0E) 的 CAN 收发落盘。
// motor_id=0 记录所有电机；单路日志独立滚动。
void can_log_open(int motor_id);
void can_log_close();
void can_log_tx(int motor_id, const uint8_t* data, int dlc);
void can_log_rx(int motor_id, uint32_t arb, const uint8_t* data, int dlc);
void can_log_tx_error(int motor_id, const uint8_t* data, int dlc, int error);

}  // namespace wheel
