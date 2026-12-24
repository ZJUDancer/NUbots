#pragma once

#include <string>
#include <vector>

namespace module::platform::rcss {
    // S-expressions have an atom followed by values or nested, named expressions.
    struct Node {
        std::string name;
        std::vector<Node> children;

        const Node* find(const std::string& tag) const;
        const Node& require(const std::string& tag) const;
        const std::string& value(size_t i = 0) const;
        double number(size_t i = 0) const;
        unsigned integer(size_t i = 0) const;
    };

    Node parse(const std::string& text);

    class Connection {
    public:
        Connection(const std::string& host, unsigned port);
        ~Connection();
        Connection(const Connection&)            = delete;
        Connection& operator=(const Connection&) = delete;
        void send(const std::string& data) const;
        std::string receive() const;

    private:
        int fd = -1;
    };
}  // namespace module::platform::rcss
