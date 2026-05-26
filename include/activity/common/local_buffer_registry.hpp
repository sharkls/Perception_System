#ifndef NEW_SYSTEM_ACTIVITY_COMMON_LOCAL_BUFFER_REGISTRY_HPP
#define NEW_SYSTEM_ACTIVITY_COMMON_LOCAL_BUFFER_REGISTRY_HPP

#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <iostream>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>

namespace newsys
{

class LocalBufferRegistryServer
{
public:
    struct TokenEntry
    {
        int fd{-1};
        uint32_t refcount{0};
        uint64_t last_acquire_ms{0};
        uint64_t last_release_ms{0};
    };

    LocalBufferRegistryServer() = default;
    ~LocalBufferRegistryServer()
    {
        Stop();
    }

    bool Start(const std::string& socket_path)
    {
        socket_path_ = socket_path;
        server_fd_ = ::socket(AF_UNIX, SOCK_STREAM, 0);
        if (server_fd_ < 0)
        {
            return false;
        }

        ::unlink(socket_path_.c_str());

        sockaddr_un addr{};
        addr.sun_family = AF_UNIX;
        std::snprintf(addr.sun_path, sizeof(addr.sun_path), "%s", socket_path_.c_str());

        if (::bind(server_fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0)
        {
            ::close(server_fd_);
            server_fd_ = -1;
            return false;
        }

        if (::listen(server_fd_, 8) < 0)
        {
            ::close(server_fd_);
            server_fd_ = -1;
            return false;
        }

        running_.store(true);
        worker_ = std::thread(&LocalBufferRegistryServer::AcceptLoop, this);
        return true;
    }

    void Stop()
    {
        running_.store(false);
        if (server_fd_ >= 0)
        {
            ::shutdown(server_fd_, SHUT_RDWR);
            ::close(server_fd_);
            server_fd_ = -1;
        }
        if (worker_.joinable())
        {
            worker_.join();
        }
        if (!socket_path_.empty())
        {
            ::unlink(socket_path_.c_str());
        }
    }

    void RegisterToken(const std::string& token, int dmabuf_fd)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        auto& entry = token_map_[token];
        entry.fd = dmabuf_fd;
    }

    bool IsTokenInUse(const std::string& token)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        ReclaimExpiredLocksLocked();
        auto it = token_map_.find(token);
        return it != token_map_.end() && it->second.refcount > 0;
    }

    void SetLeaseTimeoutMs(uint64_t lease_timeout_ms)
    {
        lease_timeout_ms_ = lease_timeout_ms;
    }

private:
    static uint64_t NowMs()
    {
        return static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now().time_since_epoch()).count());
    }

    void ReclaimExpiredLocksLocked()
    {
        const uint64_t now_ms = NowMs();
        for (auto& item : token_map_)
        {
            auto& entry = item.second;
            if (entry.refcount == 0 || entry.last_acquire_ms == 0)
            {
                continue;
            }
            if (now_ms > entry.last_acquire_ms &&
                (now_ms - entry.last_acquire_ms) > lease_timeout_ms_)
            {
                std::cerr << "[local_buffer_registry] reclaim stale token="
                          << item.first
                          << " refcount=" << entry.refcount
                          << " lease_timeout_ms=" << lease_timeout_ms_
                          << "\n";
                entry.refcount = 0;
                entry.last_release_ms = now_ms;
            }
        }
    }

    enum class RequestOp : uint8_t
    {
        Acquire = 1,
        Release = 2
    };

    struct Request
    {
        uint8_t op;
        char token[256];
    };

    struct Response
    {
        int32_t status;
    };

    void AcceptLoop()
    {
        while (running_.load())
        {
            const int client_fd = ::accept(server_fd_, nullptr, nullptr);
            if (client_fd < 0)
            {
                if (!running_.load())
                {
                    break;
                }
                continue;
            }
            HandleClient(client_fd);
            ::close(client_fd);
        }
    }

    void HandleClient(int client_fd)
    {
        Request req{};
        const ssize_t n = ::recv(client_fd, &req, sizeof(req), MSG_WAITALL);
        if (n != static_cast<ssize_t>(sizeof(req)))
        {
            return;
        }

        if (req.op == static_cast<uint8_t>(RequestOp::Release))
        {
            Response resp{};
            {
                std::lock_guard<std::mutex> lock(mutex_);
                ReclaimExpiredLocksLocked();
                auto it = token_map_.find(req.token);
                if (it != token_map_.end() && it->second.refcount > 0)
                {
                    --it->second.refcount;
                    it->second.last_release_ms = NowMs();
                    resp.status = 0;
                }
                else
                {
                    resp.status = -1;
                }
            }
            ::send(client_fd, &resp, sizeof(resp), 0);
            return;
        }

        int dmabuf_fd = -1;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            ReclaimExpiredLocksLocked();
            auto it = token_map_.find(req.token);
            if (it != token_map_.end() && it->second.fd >= 0)
            {
                dmabuf_fd = it->second.fd;
                ++it->second.refcount;
                it->second.last_acquire_ms = NowMs();
            }
        }

        Response resp{};
        resp.status = dmabuf_fd >= 0 ? 0 : -1;
        if (dmabuf_fd < 0)
        {
            ::send(client_fd, &resp, sizeof(resp), 0);
            return;
        }

        char control[CMSG_SPACE(sizeof(int))];
        std::memset(control, 0, sizeof(control));

        iovec iov{};
        iov.iov_base = &resp;
        iov.iov_len = sizeof(resp);

        msghdr msg{};
        msg.msg_iov = &iov;
        msg.msg_iovlen = 1;
        msg.msg_control = control;
        msg.msg_controllen = sizeof(control);

        cmsghdr* cmsg = CMSG_FIRSTHDR(&msg);
        cmsg->cmsg_level = SOL_SOCKET;
        cmsg->cmsg_type = SCM_RIGHTS;
        cmsg->cmsg_len = CMSG_LEN(sizeof(int));
        std::memcpy(CMSG_DATA(cmsg), &dmabuf_fd, sizeof(int));

        msg.msg_controllen = cmsg->cmsg_len;
        ::sendmsg(client_fd, &msg, 0);
    }

    std::string socket_path_;
    int server_fd_{-1};
    std::atomic<bool> running_{false};
    std::thread worker_;
    mutable std::mutex mutex_;
    std::unordered_map<std::string, TokenEntry> token_map_;
    uint64_t lease_timeout_ms_{2000};
};

class LocalBufferRegistryClient
{
public:
    int AcquireFd(const std::string& socket_path, const std::string& token) const
    {
        const int sock = ::socket(AF_UNIX, SOCK_STREAM, 0);
        if (sock < 0)
        {
            return -1;
        }

        sockaddr_un addr{};
        addr.sun_family = AF_UNIX;
        std::snprintf(addr.sun_path, sizeof(addr.sun_path), "%s", socket_path.c_str());
        if (::connect(sock, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0)
        {
            ::close(sock);
            return -1;
        }

        struct Request
        {
            uint8_t op;
            char token[256];
        } req{};
        req.op = 1;
        std::snprintf(req.token, sizeof(req.token), "%s", token.c_str());
        if (::send(sock, &req, sizeof(req), 0) != static_cast<ssize_t>(sizeof(req)))
        {
            ::close(sock);
            return -1;
        }

        struct Response
        {
            int32_t status;
        } resp{};

        char control[CMSG_SPACE(sizeof(int))];
        std::memset(control, 0, sizeof(control));

        iovec iov{};
        iov.iov_base = &resp;
        iov.iov_len = sizeof(resp);

        msghdr msg{};
        msg.msg_iov = &iov;
        msg.msg_iovlen = 1;
        msg.msg_control = control;
        msg.msg_controllen = sizeof(control);

        if (::recvmsg(sock, &msg, 0) < static_cast<ssize_t>(sizeof(resp)))
        {
            ::close(sock);
            return -1;
        }

        if (resp.status != 0)
        {
            ::close(sock);
            return -1;
        }

        int received_fd = -1;
        cmsghdr* cmsg = CMSG_FIRSTHDR(&msg);
        if (cmsg != nullptr &&
            cmsg->cmsg_level == SOL_SOCKET &&
            cmsg->cmsg_type == SCM_RIGHTS)
        {
            std::memcpy(&received_fd, CMSG_DATA(cmsg), sizeof(int));
        }

        ::close(sock);
        return received_fd;
    }

    bool ReleaseToken(const std::string& socket_path, const std::string& token) const
    {
        const int sock = ::socket(AF_UNIX, SOCK_STREAM, 0);
        if (sock < 0)
        {
            return false;
        }

        sockaddr_un addr{};
        addr.sun_family = AF_UNIX;
        std::snprintf(addr.sun_path, sizeof(addr.sun_path), "%s", socket_path.c_str());
        if (::connect(sock, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0)
        {
            ::close(sock);
            return false;
        }

        struct Request
        {
            uint8_t op;
            char token[256];
        } req{};
        req.op = 2;
        std::snprintf(req.token, sizeof(req.token), "%s", token.c_str());
        if (::send(sock, &req, sizeof(req), 0) != static_cast<ssize_t>(sizeof(req)))
        {
            ::close(sock);
            return false;
        }

        struct Response
        {
            int32_t status;
        } resp{};
        const bool ok = ::recv(sock, &resp, sizeof(resp), MSG_WAITALL) == static_cast<ssize_t>(sizeof(resp)) &&
            resp.status == 0;
        ::close(sock);
        return ok;
    }
};

}  // namespace newsys

#endif
