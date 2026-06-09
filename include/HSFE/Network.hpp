#pragma once

#include <string>
#include <vector>
#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>
#include <stdexcept>
#include <cstring>

namespace hsfe {

class UDPServer {
public:
    UDPServer(int port) : port_(port) {
        sockfd_ = socket(AF_INET, SOCK_DGRAM, 0);
        if (sockfd_ < 0) throw std::runtime_error("Socket creation failed");

        struct sockaddr_in servaddr;
        memset(&servaddr, 0, sizeof(servaddr));
        servaddr.sin_family = AF_INET;
        servaddr.sin_addr.s_addr = INADDR_ANY;
        servaddr.sin_port = htons(port_);

        if (bind(sockfd_, (const struct sockaddr *)&servaddr, sizeof(servaddr)) < 0) {
            close(sockfd_);
            throw std::runtime_error("Socket bind failed");
        }
    }

    ~UDPServer() { if (sockfd_ >= 0) close(sockfd_); }

    int receive(void* buffer, size_t size) {
        struct sockaddr_in cliaddr;
        socklen_t len = sizeof(cliaddr);
        return recvfrom(sockfd_, buffer, size, MSG_WAITALL, (struct sockaddr *)&cliaddr, &len);
    }

private:
    int sockfd_;
    int port_;
};

class UDPClient {
public:
    UDPClient(const std::string& ip, int port) : ip_(ip), port_(port) {
        sockfd_ = socket(AF_INET, SOCK_DGRAM, 0);
        if (sockfd_ < 0) throw std::runtime_error("Socket creation failed");

        memset(&servaddr_, 0, sizeof(servaddr_));
        servaddr_.sin_family = AF_INET;
        servaddr_.sin_port = htons(port_);
        servaddr_.sin_addr.s_addr = inet_addr(ip_.c_str());
    }

    ~UDPClient() { if (sockfd_ >= 0) close(sockfd_); }

    void send(const void* data, size_t size) {
        sendto(sockfd_, data, size, MSG_CONFIRM, (const struct sockaddr *)&servaddr_, sizeof(servaddr_));
    }

private:
    int sockfd_;
    std::string ip_;
    int port_;
    struct sockaddr_in servaddr_;
};

} // namespace hsfe
