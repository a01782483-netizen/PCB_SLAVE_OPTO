#pragma once
#include "SimpleUART.h"
#include <cstddef>
#include <cstdint>

// UART es un flujo: una lectura puede traer media linea o varias lineas.
// En overflow se descarta HASTA el '\n', nunca se interpreta el sufijo.
template <std::size_t Capacity = 192>
class LineReader {
public:
    template <typename Callback>
    void feed(char c, Callback callback) {
        if (c == '\n') {
            if (!_discard && _used != 0) {
                _line[_used] = '\0';
                callback(_line);
            }
            _used = 0;
            _discard = false;
        } else if (c == '\r') {
            // Aceptar tanto LF como CRLF.
        } else if (!_discard) {
            if (static_cast<unsigned char>(c) < 32 || static_cast<unsigned char>(c) > 126 || _used >= Capacity - 1) {
                _discard = true;
            } else {
                _line[_used++] = c;
            }
        }
    }

    template <typename Callback>
    void poll(SimpleUART &uart, Callback callback) {
        char bytes[128];
        // Un bloque por iteracion para no monopolizar el loop de steppers/PID.
        if (uart.available() <= 0) return;
        const int count = uart.read(bytes, sizeof(bytes));
        for (int i = 0; i < count; ++i) feed(bytes[i], callback);
    }
private:
    char _line[Capacity] = {};
    std::size_t _used = 0;
    bool _discard = false;
};
