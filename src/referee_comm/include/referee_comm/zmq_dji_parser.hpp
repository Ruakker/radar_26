#pragma once

#include <array>
#include <cstdint>
#include <cstring>
#include <functional>
#include <mutex>
#include <unordered_map>
#include <vector>

extern "C" {
#include "HRef_ID.h"
#include "drv_RefReceive.h"
}

class ZmqDjiParser {
public:
    using Callback = std::function<void(void* data)>;

    // 注册回调（按 CmdIDIndex_e 索引，与 RefSystem_V2 一致）
    void attach_callback(CmdIDIndex_e index, Callback cb);

    // 创建独立数据流，返回 stream_id
    int add_stream();

    // 喂入某路流的数据（线程安全）
    void parse(int stream_id, const uint8_t* data, size_t len);

private:
    static constexpr size_t kMaxFrameSize = (FRAME_SIZE + Rec_DATA_MAX_SIZE) * 4;

    struct StreamState {
        std::array<uint8_t, kMaxFrameSize * 2> buf{};
        size_t offset = 0;
    };

    void process_frame(const uint8_t* frame, size_t frame_len);
    CmdIDIndex_e cmd_id_to_index(uint16_t cmd_id) const;

    std::mutex mutex_;
    std::vector<StreamState> streams_;
    std::unordered_map<CmdIDIndex_e, Callback> callbacks_;

    // 最新数据存储
    DJI_Data_t data_{};
};
