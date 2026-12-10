#pragma once
#include <stdexcept>
#include <algorithm>
#include <cstdint>
#include <string>
#include <vector>
namespace serial
{
enum bytesize_t
{
    fivebits  = 5,
    sixbits   = 6,
    sevenbits = 7,
    eightbits = 8
};
enum parity_t
{
    parity_none,
    parity_odd,
    parity_even
};
enum stopbits_t
{
    stopbits_one,
    stopbits_two
};
enum flowcontrol_t
{
    flowcontrol_none,
    flowcontrol_software,
    flowcontrol_hardware
};
struct Timeout
{
    static Timeout simpleTimeout(uint32_t)
    {
        return {};
    }
};
class Serial
{
public:
    inline static std::vector<uint8_t> incoming;
    inline static std::vector<uint8_t> sent;
    inline static bool fail_write = false;
    inline static int live_instances = 0, close_calls = 0;
    Serial(const std::string &, uint32_t, Timeout, bytesize_t, parity_t, stopbits_t, flowcontrol_t)
    {
        ++live_instances;
    }
    ~Serial() { --live_instances; }
    bool isOpen() const
    {
        return open_;
    }
    void close()
    {
        if (open_) ++close_calls;
        open_ = false;
    }
    size_t available() const
    {
        return incoming.size();
    }
    size_t read(uint8_t *p, size_t n)
    {
        n = std::min(n, incoming.size());
        std::copy_n(incoming.begin(), n, p);
        incoming.erase(incoming.begin(), incoming.begin() + n);
        return n;
    }
    size_t write(const uint8_t *p, size_t n)
    {
        if (fail_write) throw std::runtime_error("Simulated TX disconnect");
        sent.assign(p, p + n);
        return n;
    }

private:
    bool open_ = true;
};
} // namespace serial
