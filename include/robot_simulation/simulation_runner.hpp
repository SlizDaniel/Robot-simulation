#pragma once
#include <robot_simulation/types.hpp>
#include <robot_simulation/scene_config.hpp>
#include <robot_simulation/simulation.hpp>
#include <robot_simulation/simulation_snapshot.hpp>
#include <robot_simulation/sensor_description.hpp>
#include <robot_simulation/observed_grid.hpp>
#include <robot_simulation/math_constants.hpp>
#include <robot_simulation/exploration.hpp>
#include <cstddef>
#include <memory>
#include <vector>

namespace robot_simulation {
    enum class ControlMode{Reactive, Manual, Navigation, Idle, Scanning};
    enum class NavigationStatus{Idle, FollowingPath, GoalReached, Blocked, Failed};
    enum class ScanStatus{Idle, Scanning, Complete, Cancelled, Blocked, Failed};
    enum class MapSource{GroundTruth, Observed};
    enum class ExplorationStatus{Idle, Exploring, Reached, GaveUp, Cancelled};

    struct ScanSettings{
        double resolution = 0.1;
        double sample_angle = pi/36.0;
        double angular_speed = pi/3;
    };

    class SimulationRunner{
        public:
        explicit SimulationRunner(const SceneConfig& config);

        ~SimulationRunner();

        SimulationUpdate update();

        void reset();

        ControlMode getControlMode() const;

        void setManualVelocity(Velocity velocity);

        void stop();

        ScanStatus getScanStatus () const {return scan_status_;}

        void startScan ();

        MappingMeasurement observe(double resolution);

        const ObservedGrid& getObservedGrid() const;

        std::vector<Point> navigateTo(const Point& goal, int cells_per_side = 20,
            double safety_margin = 0.0, std::size_t max_steps = 10000, 
            MapSource map_source = MapSource::GroundTruth);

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

        void startExploration(const Point& goal, const ExplorationSettings& settings = {});

        ExplorationStatus getExplorationStatus() const;

        std::size_t getExplorationScanCount() const;

        private:
        struct Session;
        std::unique_ptr<Session> session_;
        SceneConfig config_;
        ScanSettings scan_settings_;
        ScanStatus scan_status_ = ScanStatus::Idle;

        void advanceExploration(bool step_accepted);
    };
}//robot_simulation
