#pragma once

#include <zmq.hpp>
#include <thread>
#include <atomic>
#include <functional>
#include <vector>
#include <string>
#include <cstring>
#include <iostream>

class ZmqReceiver {
public:
    using CallbackFunc = std::function<void(const uint8_t* data, size_t len)>;

    /**
     * @brief 构造函数
     * @param endpoint ZMQ 连接地址，例如 "tcp://127.0.0.1:5555"
     * @param type socket 类型，默认为 ZMQ_PULL，也可以是 ZMQ_SUB
     */
    ZmqReceiver(const std::string& endpoint, int type = ZMQ_PULL) 
        : context_(1), socket_(context_, type), endpoint_(endpoint) {
        
        // 设置接收超时时间 (100ms)，这对于线程能够优雅退出非常重要
        // 如果不设置，recv 会无限阻塞，导致析构时线程 join 卡死
        int timeout_ms = 100;
        socket_.set(zmq::sockopt::rcvtimeo, timeout_ms);
        
        // 如果是 SUB 模式，必须设置订阅过滤器（空字符串表示接收所有）
        if (type == ZMQ_SUB) {
            socket_.set(zmq::sockopt::subscribe, "");
        }
    }

    // 析构函数：确保线程停止
    ~ZmqReceiver() {
        stop();
    }

    // 禁止拷贝，因为 zmq::socket_t 不可拷贝
    ZmqReceiver(const ZmqReceiver&) = delete;
    ZmqReceiver& operator=(const ZmqReceiver&) = delete;

    /**
     * @brief 注册回调函数
     */
    void set_callback(CallbackFunc cb) {
        callback_ = std::move(cb);
    }

    /**
     * @brief 启动接收线程
     */
    void start() {
        if (running_) return;

        try {
            std::cout << "[ZMQ] Connecting to " << endpoint_ << "..." << std::endl;
            socket_.connect(endpoint_);
            std::cout << "[ZMQ] Connected to " << endpoint_ << "..." << std::endl;

            running_ = true;
            // 启动后台线程
            worker_thread_ = std::thread(&ZmqReceiver::receive_loop, this);
            std::cout << "[ZMQ] Receiver started." << std::endl;
        } catch (const zmq::error_t& e) {
            std::cerr << "[ZMQ] Connection failed: " << e.what() << std::endl;
        }
    }

    /**
     * @brief 停止接收线程
     */
    void stop() {
        if (!running_) return;
        
        running_ = false; // 设置标志位，让线程循环在下一次超时后退出
        
        if (worker_thread_.joinable()) {
            worker_thread_.join(); // 等待线程结束
        }
        
        // 可选：显式关闭 socket
        socket_.close();
        std::cout << "[ZMQ] Receiver stopped." << std::endl;
    }

private:
    /**
     * @brief 内部接收循环
     */
    void receive_loop() {
        std::cout << "[ZMQ] Receiver thread started." << std::endl;
        while (running_) {
            try {
                zmq::message_t msg;

                // recv 返回 std::optional (cppzmq 新版) 或 bool (旧版)
                // 这里的 recv_flags::none 配合构造函数里的 rcvtimeo 使用
                auto result = socket_.recv(msg, zmq::recv_flags::none);

                if (result) {
                    // 收到数据
                    if (callback_) {
                        callback_(static_cast<const uint8_t*>(msg.data()), msg.size());
                    }
                } else {
                    // 超时或 EAGAIN，继续循环检查 running_ 标志
                }
            } catch (const zmq::error_t& e) {
                std::cerr << "[ZMQ] Receiver error: " << e.what() << std::endl;
            } catch (const std::exception& e) {
                std::cerr << "[ZMQ] Receiver exception: " << e.what() << std::endl;
            }
        }
    }

    zmq::context_t context_;
    zmq::socket_t socket_;
    std::string endpoint_;
    
    std::thread worker_thread_;
    std::atomic<bool> running_{false}; // 线程安全标志位
    CallbackFunc callback_;
};

/**
 * @brief 发送给 GNURadio 的干扰波难度命令
 */
struct GnuradioDifficultyCmd {
    uint8_t difficulty;  // 1, 2, 或 3
};

/**
 * @brief ZMQ 数据发送器
 */
class ZmqSender {
public:
    ZmqSender(const std::string& endpoint, int type = ZMQ_PUSH)
        : context_(1), socket_(context_, type), endpoint_(endpoint) {}

    ~ZmqSender() { stop(); }

    ZmqSender(const ZmqSender&) = delete;
    ZmqSender& operator=(const ZmqSender&) = delete;

    void start() {
        try {
            std::cout << "[ZMQ Sender] Connecting to " << endpoint_ << "..." << std::endl;
            socket_.connect(endpoint_);
            std::cout << "[ZMQ Sender] Connected." << std::endl;
        } catch (const zmq::error_t& e) {
            std::cerr << "[ZMQ Sender] Connection failed: " << e.what() << std::endl;
        }
    }

    void stop() {
        socket_.close();
    }

    bool send(const uint8_t* data, size_t len) {
        try {
            zmq::message_t msg(len);
            memcpy(msg.data(), data, len);
            auto result = socket_.send(msg, zmq::send_flags::dontwait);
            if (!result) {
                std::cerr << "[ZMQ Sender] Send would block, dropped" << std::endl;
                return false;
            }
            return true;
        } catch (const zmq::error_t& e) {
            if (e.num() == EAGAIN) {
                std::cerr << "[ZMQ Sender] Send would block, dropped" << std::endl;
            } else {
                std::cerr << "[ZMQ Sender] Send failed: " << e.what() << std::endl;
            }
            return false;
        }
    }

private:
    zmq::context_t context_;
    zmq::socket_t socket_;
    std::string endpoint_;
};