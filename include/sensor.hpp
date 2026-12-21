#pragma once

#include <memory>
#include <string>

class Sensor
{
public:
    explicit Sensor(std::string name);
    ~Sensor();

    Sensor(const Sensor &) = delete;
    Sensor &operator=(const Sensor &) = delete;

    Sensor(Sensor &&) noexcept = default;
    Sensor &operator=(Sensor &&) noexcept = default;

    void read_telemetry() const;

private:
    std::string name_;
    std::unique_ptr<int[]> heap_buffer_;
};
