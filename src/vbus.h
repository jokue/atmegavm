#pragma once

#include <cstdint>
#include <functional>
#include <vector>
#include <map>


/*
MAPPING:

+--------------------+ -------------------
|                    |      A
| 0x0000             |      P
|                    |      P
|                    |
|  Flash             |      S
|                    |      P
|                    |      A
|                    |      C
|                    |      E
| 0x3FFF             |
+--------------------+ -------------------
| x4000              |
| SRAM Register Data |      D
| 0x401F             |      A
+--------------------+      T
| 0x4020             |      A
| SRAM IO Reg        |
| 0x405F             |      S
+--------------------+      P
|                    |      A
| 0x4060             |      C
| ...                |      E
|                    |
|                    |
| SRAM Internal      |
| 2KByte             |
|                    |
| ...                |
|                    |
| 0x485F             |
+--------------------+ -------------------
*/


class comp;

class vbus {

public:
    vbus();

    void add_member(comp *mem);
    void bus_out_info(int port, std::function<void (int, uint16_t)> *out);
    void bus_in_info(int port, std::function<void (int, uint16_t*)> *in);

    void bus_load_info(int addr, uint16_t **memp);
    void bus_store_info(int addr, uint16_t **memp);

    void bus_out(int port, uint16_t val);
    void bus_in(int port, uint16_t *val);

    void bus_load(int addr, uint16_t *val);
    void bus_store(int addr, uint16_t val);


private:

    std::vector<comp*> components{};

    std::function<void (int, uint16_t*)> out_fun;
    std::function<void (int, uint16_t)> in_fun;
    std::function<void (int, uint16_t*)> load_fun;
    std::function<void (int, uint16_t)> store_fun;


};

