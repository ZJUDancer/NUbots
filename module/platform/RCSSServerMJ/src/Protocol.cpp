#include "Protocol.hpp"

#include <arpa/inet.h>
#include <charconv>
#include <cmath>
#include <netdb.h>
#include <netinet/tcp.h>
#include <stdexcept>
#include <system_error>
#include <unistd.h>

namespace module::platform::rcss {
    const Node* Node::find(const std::string& tag) const {
        for (const auto& child : children) {
            if (child.name == tag)
                return &child;
        }
        return nullptr;
    }

    const Node& Node::require(const std::string& tag) const {
        if (const auto* node = find(tag))
            return *node;
        throw std::runtime_error("missing " + tag + " in " + name);
    }

    const std::string& Node::value(size_t i) const {
        return children.at(i).name;
    }

    double Node::number(size_t i) const {
        const auto& s = value(i);
        double v;
        const auto [end, ec] = std::from_chars(s.data(), s.data() + s.size(), v);
        if (ec != std::errc{} || end != s.data() + s.size() || !std::isfinite(v)) {
            throw std::runtime_error("invalid number in " + name);
        }
        return v;
    }

    unsigned Node::integer(size_t i) const {
        const double v = number(i);
        if (v < 0 || v > UINT32_MAX || v != std::floor(v))
            throw std::runtime_error("invalid integer in " + name);
        return static_cast<unsigned>(v);
    }

    Node parse(const std::string& text) {
        Node root{"frame", {}};
        std::vector<Node*> stack{&root};
        size_t i = 0;
        while ((i = text.find_first_not_of(" \t\r\n", i)) != std::string::npos) {
            if (text[i] == ')') {
                if (stack.size() == 1)
                    throw std::runtime_error("unexpected )");
                stack.pop_back();
                ++i;
                continue;
            }
            const bool group = text[i] == '(';
            if (group)
                i = text.find_first_not_of(" \t\r\n", i + 1);
            const auto end = text.find_first_of("() \t\r\n", i);
            if (end == i || end == std::string::npos || stack.size() > 32 || (!group && stack.size() == 1)) {
                throw std::runtime_error("malformed S-expression");
            }
            auto& node = stack.back()->children.emplace_back(Node{text.substr(i, end - i), {}});
            if (group)
                stack.push_back(&node);
            i = end;
        }
        if (stack.size() != 1 || root.children.empty())
            throw std::runtime_error("incomplete frame");
        if (root.find("error"))
            throw std::runtime_error(text.substr(0, 200));
        return root;
    }

    Connection::Connection(const std::string& host, unsigned port) {
        addrinfo hints{}, *addresses = nullptr;
        hints.ai_socktype = SOCK_STREAM;
        int error         = getaddrinfo(host.c_str(), std::to_string(port).c_str(), &hints, &addresses);
        if (error)
            throw std::runtime_error(gai_strerror(error));
        for (auto* a = addresses; a; a = a->ai_next) {
            fd = socket(a->ai_family, SOCK_STREAM, 0);
            if (fd < 0)
                continue;
            const timeval timeout{15, 0};
            const int enabled = 1;
            setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
            setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));
            setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &enabled, sizeof(enabled));
            if (connect(fd, a->ai_addr, a->ai_addrlen) == 0)
                break;
            close(fd);
            fd = -1;
        }
        freeaddrinfo(addresses);
        if (fd < 0)
            throw std::system_error(errno, std::generic_category(), "connect " + host);
    }

    Connection::~Connection() {
        close(fd);
    }

    void Connection::send(const std::string& data) const {
        const uint32_t size = htonl(data.size());
        const auto packet   = std::string(reinterpret_cast<const char*>(&size), 4) + data;
        for (size_t sent = 0; sent < packet.size();) {
            const auto n = ::send(fd, packet.data() + sent, packet.size() - sent, MSG_NOSIGNAL);
            if (n < 0 && errno == EINTR)
                continue;
            if (n <= 0)
                throw std::system_error(errno, std::generic_category(), "send frame");
            sent += n;
        }
    }

    std::string Connection::receive() const {
        auto read_all = [this](char* buf, size_t size) {
            while (size) {
                const auto n = recv(fd, buf, size, 0);
                if (n < 0 && errno == EINTR)
                    continue;
                if (n < 0)
                    throw std::system_error(errno, std::generic_category(), "receive frame");
                if (!n)
                    throw std::runtime_error("server disconnected");
                buf += n;
                size -= n;
            }
        };
        uint32_t length;
        read_all(reinterpret_cast<char*>(&length), 4);
        length = ntohl(length);
        if (!length || length > 64 * 1024 * 1024)
            throw std::runtime_error("invalid frame length");
        std::string data(length, '\0');
        read_all(data.data(), length);
        return data;
    }
}  // namespace module::platform::rcss
