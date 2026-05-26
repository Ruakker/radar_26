#include "referee_comm/referee_logger.hpp"

extern "C" {

void ref_log_serial_rx(const uint8_t* data, size_t len) {
    RefereeLogger::instance().log("SERIAL_RX", data, len);
}

void ref_log_serial_tx(const uint8_t* data, size_t len) {
    RefereeLogger::instance().log("SERIAL_TX", data, len);
}

}  // extern "C"
