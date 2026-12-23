#pragma once
#include <robot_simulation/types.hpp>
#include <robot_simulation/scene_config.hpp>
#include <robot_simulation/simulation.hpp>
#include <robot_simulation/simulation_snapshot.hpp>
#include <robot_simulation/sensor_description.hpp>
#include <robot_simulation/observed_grid.hpp>
#include <cstddef>
#include <memory>
#include <vector>

namespace robot_simulation {
    enum class ControlMode{Reactive, Manual, Navigation, Idle};
    enum class NavigationStatus{Idle, FollowingPath, GoalReached, Blocked, Failed};

    class SimulationRunner{
        public:
        explicit SimulationRunner(const SceneConfig& config);

        ~SimulationRunner();

        SimulationUpdate update();

        void reset();

        ControlMode getControlMode() const;

        void setManualVelocity(Velocity velocity);

        void stop();

        MappingMeasurement observe(double resolution);

        const ObservedGrid& getObservedGrid() const;

        std::vector<Point> navigateTo(const Point& goal, int cells_per_side = 20,
            double safety_margin = 0.0, std::size_t max_steps = 10000);

        NavigationStatus getNavigationStatus() const;

        const std::vector<Point>& getNavigationPath() const;

        const std::vector<Pose>& getTrajectory() const;

        std::size_t getActiveWaypointIndex() const;

        Pose getRobotPose() const;
        
        Velocity getRobotVelocity() const;

        std::size_t getSimulationStep() const;
    
        double getSimulationTime() const;

        bool isStopped() const;

        SimulationSnapshot getSimulationSnapshot() const;

        SceneConfig getSceneConfig() const;

        std::vector<SensorDescription> getSensorDescriptions() const;

        private:
        struct Session;
        std::unique_ptr<Session> session_;
        SceneConfig config_;

    };
}//robot_simulation
