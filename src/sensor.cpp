#include "sensor.hpp"
#include <iostream>

Sensor::Sensor(std::string name)
    : name_(std::move(name)),
      heap_buffer_(std::make_unique<int[]>(10))
{
    std::cout << "[Hardware Connected] " << name_
              << " initialized. Heap buffer allocated at: " << heap_buffer_.get() << "\n";
}

Sensor::~Sensor()
{
    if (heap_buffer_)
    {
        std::cout << "[Hardware Disconnected] " << name_ << " releasing dynamic heap buffer.\n";
    }
}

void Sensor::read_telemetry() const
{
    std::cout << "[Telemetry] Reading from " << name_ << "...\n";
}
