#ifndef MINISERVER_H
#define MINISERVER_H

#include <string>
#include <iostream>
#include <functional>
#include <unordered_map>
#include <sstream>

#ifdef _WIN32
    #include <winsock2.h>
    #include <ws2tcpip.h>
    #pragma comment(lib, "ws2_32.lib")
    typedef SOCKET SocketType;
    #define INVALID_SOCK INVALID_SOCKET
    #define CLOSE_SOCK closesocket
#else
    #include <sys/socket.h>
    #include <netinet/in.h>
    #include <unistd.h>
    typedef int SocketType;
    #define INVALID_SOCK -1
    #define CLOSE_SOCK close
#endif

struct HttpRequest {
    std::string method;
    std::string path;
    std::unordered_map<std::string, std::string> query;
};

using RouteHandler = std::function<std::pair<std::string, std::string>(const HttpRequest&)>;

class MiniServer {
private:
    int port;
    SocketType serverSocket;

    static std::string urlDecode(const std::string& str) {
        std::string out;
        for (size_t i = 0; i < str.size(); ++i) {
            if (str[i] == '%' && i + 2 < str.size()) {
                int val = 0;
                std::istringstream iss(str.substr(i + 1, 2));
                if (iss >> std::hex >> val) {
                    out += static_cast<char>(val);
                    i += 2;
                }
            } else if (str[i] == '+') {
                out += ' ';
            } else {
                out += str[i];
            }
        }
        return out;
    }

    static HttpRequest parseRequest(const std::string& raw) {
        HttpRequest req;
        std::istringstream stream(raw);
        std::string fullUrl, version;
        stream >> req.method >> fullUrl >> version;

        size_t qPos = fullUrl.find('?');
        if (qPos == std::string::npos) {
            req.path = fullUrl;
        } else {
            req.path = fullUrl.substr(0, qPos);
            std::string qs = fullUrl.substr(qPos + 1);
            std::istringstream qStream(qs);
            std::string pair;
            while (std::getline(qStream, pair, '&')) {
                size_t eq = pair.find('=');
                if (eq != std::string::npos) {
                    req.query[urlDecode(pair.substr(0, eq))] = urlDecode(pair.substr(eq + 1));
                }
            }
        }
        return req;
    }

public:
    MiniServer(int p) : port(p), serverSocket(INVALID_SOCK) {}

    void start(RouteHandler handler) {
#ifdef _WIN32
        WSADATA wsaData;
        if (WSAStartup(MAKEWORD(2, 2), &wsaData) != 0) {
            std::cerr << "[FATAL] WSAStartup failed.\n";
            return;
        }
#endif
        serverSocket = socket(AF_INET, SOCK_STREAM, 0);
        if (serverSocket == INVALID_SOCK) {
            std::cerr << "[FATAL] Could not create socket.\n";
            return;
        }

        int opt = 1;
        setsockopt(serverSocket, SOL_SOCKET, SO_REUSEADDR, (const char*)&opt, sizeof(opt));

        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = INADDR_ANY;
        addr.sin_port = htons(port);

        if (bind(serverSocket, (sockaddr*)&addr, sizeof(addr)) < 0) {
            std::cerr << "[FATAL] Port " << port << " is already in use.\n";
            CLOSE_SOCK(serverSocket);
            return;
        }

        if (listen(serverSocket, 16) < 0) {
            std::cerr << "[FATAL] Listen failed.\n";
            CLOSE_SOCK(serverSocket);
            return;
        }

        std::cout << "\n==========================================================\n";
        std::cout << "  AEGISPULSE COMMAND SERVER ONLINE\n";
        std::cout << "  Open GUI in Browser: http://127.0.0.1:" << port << "/\n";
        std::cout << "==========================================================\n\n";

        while (true) {
            sockaddr_in clientAddr{};
            socklen_t clientLen = sizeof(clientAddr);
            SocketType clientSock = accept(serverSocket, (sockaddr*)&clientAddr, &clientLen);
            if (clientSock == INVALID_SOCK) continue;

            char buffer[8192] = {0};
            int bytesRead = recv(clientSock, buffer, sizeof(buffer) - 1, 0);
            if (bytesRead > 0) {
                std::string rawReq(buffer, bytesRead);
                HttpRequest req = parseRequest(rawReq);

                std::string contentType = "application/json";
                std::string body = "{}";

                if (req.method == "OPTIONS") {
                    body = "";
                } else {
                    auto res = handler(req);
                    contentType = res.first;
                    body = res.second;
                }

                std::ostringstream resp;
                resp << "HTTP/1.1 200 OK\r\n"
                     << "Content-Type: " << contentType << "; charset=utf-8\r\n"
                     << "Access-Control-Allow-Origin: *\r\n"
                     << "Access-Control-Allow-Methods: GET, POST, OPTIONS\r\n"
                     << "Content-Length: " << body.size() << "\r\n"
                     << "Connection: close\r\n\r\n"
                     << body;

                std::string respStr = resp.str();
                send(clientSock, respStr.c_str(), static_cast<int>(respStr.size()), 0);
            }
            CLOSE_SOCK(clientSock);
        }
    }
};

#endif
