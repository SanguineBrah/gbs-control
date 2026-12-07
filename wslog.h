#ifndef WSLOG_H_
#define WSLOG_H_

// Bounded websocket output for the log mirror and status pings.
//
// The bundled WebSockets library runs on ESPAsyncTCP (NETWORK_ESP8266_ASYNC). Its AsyncTCPbuffer
// never refuses data: while a client's link is slow it chains another TCP_MSS-sized cbuf on the
// heap for every write, until free heap falls under 4 KB (then it truncates) or an allocation
// fails (then it panics). The firmware used to guard against this by disconnecting every client
// whenever free heap fell under a threshold, which dropped the web UI and log viewers whenever
// WiFi got slow (exactly when the log is needed) and fragmented the heap with reconnects.
//
// Instead, check each client's own backlog before sending and skip that client while it is behind.
// Websocket memory is then bounded at about WSLOG_CLIENT_BACKLOG_MAX per client.
//
// A client that stops acknowledging altogether is still closed by ESPAsyncTCP after 5 s
// (ASYNC_MAX_ACK_TIME; AsyncTCPbuffer closes on the ack timeout). That only affects that client,
// and frees one of the two client slots for the web UI's reconnect.

#include "src/WebSocketsServer.h"

// Skip sending to a client while it has more than this many bytes still queued.
#ifndef WSLOG_CLIENT_BACKLOG_MAX
#define WSLOG_CLIENT_BACKLOG_MAX 2048
#endif

// Last resort: below this much free heap, disconnect all clients to release their queues before
// ESPAsyncTCP gets near its out-of-memory panic. Bounded queues should keep us far from it.
#ifndef WSLOG_CRITICAL_HEAP
#define WSLOG_CRITICAL_HEAP 8000
#endif

// Reads AsyncTCPbuffer's (protected) transmit chain to measure how much is still queued.
// Forming the member pointer through a derived class is the standard-conforming way to do this;
// no AsyncTCPbufferPeek object is ever created.
struct AsyncTCPbufferPeek : AsyncTCPbuffer
{
    static size_t queued(AsyncTCPbuffer *b)
    {
        cbuf *AsyncTCPbuffer::*readChain = &AsyncTCPbufferPeek::_TXbufferRead;
        size_t n = 0;
        for (cbuf *c = b->*readChain; c != nullptr; c = c->next) {
            n += c->available();
        }
        return n;
    }
};

class GbsWebSocketsServer : public WebSocketsServer
{
public:
    using WebSocketsServer::WebSocketsServer;

    // Bytes still queued for client num, or -1 if that slot is not connected.
    int32_t queuedBytes(uint8_t num)
    {
        if (num >= WEBSOCKETS_SERVER_CLIENT_MAX) {
            return -1;
        }
        WSclient_t *client = &_clients[num];
        if (!clientIsConnected(client) || client->tcp == nullptr) {
            return -1;
        }
        return (int32_t)AsyncTCPbufferPeek::queued(client->tcp);
    }

    // True if client num is connected and not too far behind to take more data.
    bool canTake(uint8_t num)
    {
        int32_t q = queuedBytes(num);
        return q >= 0 && q <= WSLOG_CLIENT_BACKLOG_MAX;
    }

    // Disconnects everyone if the heap is critically low. Returns true if it did.
    bool guardHeap()
    {
        uint32_t free = ESP.getFreeHeap();
        if (free < WSLOG_CRITICAL_HEAP) {
            disconnect();
            // Serial, not SerialM: the log mirror calls this
            Serial.printf("\n(WS): heap critical (%u bytes free), disconnected websocket clients\n", (unsigned)free);
            return true;
        }
        return false;
    }
};

#endif // WSLOG_H_
