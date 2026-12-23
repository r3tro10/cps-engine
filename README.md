# CPS-Engine: C++20 Cyber-Physical Control & HAL Framework

A modular C++20 control and hardware abstraction engine designed for deterministic closed-loop actuation, sensor fleet lifecycle management, and spatial robotics simulation.

The end-to-end processing pipeline follows: **Simulate/Step → Observe State → Compute Effort → Actuate Command**.

## Implemented Architecture (Phases 1 & 2)

* **Closed-Loop PID Control (`PIDController`):** Bounded discrete-time feedback controller featuring actuator saturation clamping (`std::clamp`), integral anti-windup, zero/negative time-step fail-safes, and derivative-on-measurement to eliminate setpoint derivative kick.
* **Hardware Abstraction Layer (`IActuator` / `ISensor`):** Pure virtual, non-copyable hardware contracts decoupling high-level control loops from underlying driver physics and telemetry buses.
* **Deterministic 50 Hz Execution Loop:** Monotonic clock synchronization (`std::chrono::steady_clock`) driving damped actuator dynamics to sub-microradian steady-state convergence.
* **RAII Resource Management (`Sensor` & `SensorManager`):** Exclusive hardware handle and dynamic buffer ownership via `std::unique_ptr` and move semantics (`std::move`), guaranteeing deterministic teardown with zero manual `delete[]` calls.
* **3D Spatial Kinematics (`KinematicsSolver`):** Analytical 3-DOF forward kinematics (`Eigen::Matrix4d` SE(3) poses) and inverse kinematics (`std::optional<Eigen::Vector3d>`) with IEEE 754 finiteness guards (`allFinite()`) and workspace boundary validation.
* **Zero-Sleep Verification Suite (`CTest`):** Deterministic unit tests verifying saturation bounds, bad time-step rejection, derivative-kick suppression, SO(3) orthogonality/determinant invariants, singularity clamping, and closed-loop convergence.

## Project Structure

```text
CPS-Engine/
├── CMakeLists.txt
├── README.md
├── include/
│   └── cps/
│       ├── control/
│       │   └── PIDController.hpp
│       ├── core/
│       │   ├── Sensor.hpp
│       │   └── SensorManager.hpp
│       ├── hal/
│       │   ├── IActuator.hpp
│       │   └── ISensor.hpp
│       └── kinematics/
│           └── KinematicsSolver.hpp
├── src/
│   ├── main.cpp
│   ├── control/
│   │   └── PIDController.cpp
│   ├── core/
│   │   ├── Sensor.cpp
│   │   └── SensorManager.cpp
│   └── kinematics/
│       └── KinematicsSolver.cpp
└── tests/
    ├── CMakeLists.txt
    ├── test_pid.cpp
    ├── test_raii.cpp
    └── test_kinematics.cpp
```

## Class Diagram

```mermaid
classDiagram
    class IActuator {
        <<interface>>
        +actuate(double command)* void
        +getState()* double
    }

    class ISensor {
        <<interface>>
        +read()* double
        +getTimestamp()* steady_clock::time_point
    }

    class PIDController {
        -double kp_, ki_, kd_
        -double min_out_, max_out_
        -double integral_, prev_measurement_
        +compute(double setpoint, double measurement, double dt) double
        +reset() void
    }

    class Sensor {
        -std::unique_ptr~double~ buffer_
        +read() double
    }

    class SensorManager {
        -std::vector~std::unique_ptr~ISensor~~ sensors_
        +registerSensor(std::unique_ptr~ISensor~ sensor) void
        +pollAll() std::vector~double~
    }

    class KinematicsSolver {
        +forwardKinematics(Eigen::Vector3d joints) Eigen::Matrix4d
        +inverseKinematics(Eigen::Vector3d target) std::optional~Eigen::Vector3d~
    }

    ISensor <|.. Sensor
    SensorManager o-- ISensor : manages
    PIDController ..> IActuator : commands
    PIDController ..> ISensor : observes
```

## Sequence Diagram

```mermaid
sequenceDiagram
    autonumber
    participant Clock as steady_clock (50 Hz)
    participant Sim as Plant / Environment
    participant Sens as SensorManager (ISensor)
    participant PID as PIDController
    participant Act as IActuator

    loop Every 20 ms (50 Hz)
        Clock->>Sim: Simulate / Step physics
        Sim-->>Sens: Update physical state
        Clock->>Sens: Observe State (pollAll)
        Sens-->>PID: Return filtered measurement
        PID->>PID: Compute Effort (clamp + anti-windup)
        PID->>Act: Actuate Command (effort)
        Act-->>Sim: Apply damped force/torque
        Clock->>Clock: sleep_until(next_tick)
    end
```

## Active Development Roadmap

* **Phase 1 (Implemented):** C++20 Hardware Abstraction Layer, RAII resource lifecycle, and 50 Hz closed-loop PID controller.
* **Phase 2 (Implemented):** 3D Forward & Inverse Kinematics solver utilizing Eigen3 $SE(3)$ homogeneous transformations, IEEE 754 finiteness guards, and boundary singularity validation.
* **Phase 3 (Planned — Jan/Feb 2027):** Asynchronous ONNX Runtime perception worker thread with stale-timestamp safety watchdog feeding target updates to the 50 Hz control loop, packaged in a reproducible Ubuntu 24.04 Docker container.

## Build and Run

### Requirements

* CMake 3.10+
* C++20 compatible compiler (Clang / GCC / MSVC)
* Eigen3
* macOS or Linux

### Build & Verification

From the project root:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build --output-on-failure
./build/cps_engine
```

