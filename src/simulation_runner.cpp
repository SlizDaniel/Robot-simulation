#include <robot_simulation/simulation_runner.hpp>
#include <robot_simulation/robot.hpp>
#include <robot_simulation/simulation.hpp>
#include <robot_simulation/distance_sensor.hpp>
#include <robot_simulation/scene_config.hpp>
#include <robot_simulation/types.hpp>
#include <robot_simulation/distance_sensors_front_setup.hpp>
#include <robot_simulation/controller.hpp>
#include <robot_simulation/avoid_obstacles_controller.hpp>
#include <robot_simulation/environment.hpp>
#include <robot_simulation/obstacle.hpp>
#include <robot_simulation/math_constants.hpp>
#include <robot_simulation/occupancy_grid.hpp>
#include <robot_simulation/occupancy_mapper.hpp>
#include <robot_simulation/path_planner.hpp>
#include <robot_simulation/rotation_scan.hpp>
#include "exploration_constants.hpp"
#include <algorithm>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <optional>


namespace robot_simulation{
    namespace{
        constexpr double goal_tolerance = 0.05;
        constexpr double max_manual_linear_speed = 5.0;
        constexpr double max_manual_angular_speed = 2.0 * pi;
        std::optional<SquareId> nearestSafeCell(const OccupancyGrid& grid, const Point& from){
            std::optional<SquareId> nearest;
            double nearest_distance = exploration_max_escape_distance;
            for (std::size_t row = 0; row < grid.getRowCount(); ++row){
                for (std::size_t column = 0; column < grid.getColumnCount(); ++column){
                    const SquareId cell{column, row};
                    if (grid.isOccupied(cell)){
                        continue;
                    }
                    const Point centre = grid.getSquareCentre(cell);
                    const double distance = std::hypot(centre.x - from.x, centre.y - from.y);
                    if (distance < nearest_distance){
                        nearest = cell;
                        nearest_distance = distance;
                    }
                }
            }
            return nearest;
        }
    }

    struct SimulationRunner::Session
    {
        Environment environment;
        Robot robot;
        std::unique_ptr <Simulation> simulation;
        std::unique_ptr <Controller> controller;
        std::optional<SimulationUpdate> last_update;
        std::optional<OccupancyGrid> occupancy_grid;
        std::optional<ObservedGrid> observed_grid;
        int grid_cells_per_side = 0;
        double grid_safety_margin = 0.0;
        std::vector<Point> navigation_path;
        std::size_t next_waypoint = 0;
        std::size_t navigation_steps = 0;
        std::size_t max_navigation_steps = 0;
        NavigationStatus navigation_status = NavigationStatus::Idle;
        ControlMode control_mode = ControlMode::Reactive;
        ExplorationStatus exploration_status = ExplorationStatus::Idle;
        ExplorationSettings exploration_settings;
        std::size_t exploration_scan_count = 0;
        Point exploration_goal{};
        std::vector<Point> earlier_scan_positions;
        Velocity manual_velocity{};
        std::optional<RotationScan> scan;
        bool stopped = false;
        struct RouteInfo{
            MapSource source = MapSource::GroundTruth;
            double safety_margin = 0.0;
            std::size_t checked_revision = 0;
        };
        RouteInfo route;

        explicit Session (const SceneConfig& config):
        environment(config.environment_size),
        robot(config.robot.pose, config.robot.velocity, config.robot.size),
        controller(std::make_unique<AvoidObstaclesController>(config.controller.safe_distance,
                                                config.controller.critical_distance,
                                                config.controller.velocity_gain_critical))
        {
            if (config.sensor_mounts.empty()){
                throw std::invalid_argument("Robot needs at least one distance sensor");
            }
            setupDistanceSensorsOnRobot(robot, config.sensor_mounts);
            for (const auto& obstacle : config.obstacles){
                environment.addObstacle(Obstacle(obstacle.pose, obstacle.size));
            }
            if (!environment.isRobotInside(robot)){
                throw std::invalid_argument("Robot outside environment!");
            }
            if (environment.collides(robot)){
                throw std::invalid_argument("Robot collides!");
            }
            simulation = std::make_unique <Simulation> (config.dt, robot, environment, 
                                                        config.ray_count);
        }

        void clearNavigation(){
            navigation_status = NavigationStatus::Idle;
            navigation_path.clear();
            next_waypoint = 0;
            navigation_steps = 0;
            max_navigation_steps = 0;
        }
    };

    SimulationRunner::SimulationRunner(const SceneConfig& config):
            session_(std::make_unique<Session>(config)),
            config_(config){}

    SimulationRunner::~SimulationRunner() = default;

    ControlMode SimulationRunner::getControlMode() const{
        return session_->control_mode;
    }

    void SimulationRunner::setManualVelocity(Velocity velocity){
        if (session_->stopped){
            throw std::logic_error("Session stopped! Reset required.");
        }
        if (session_->control_mode == ControlMode::Navigation){
            throw std::logic_error("Manual velocity requires cancelling active navigation first");
        }
        if (session_->control_mode == ControlMode::Scanning){
            throw std::logic_error("Manual velocity requires cancelling the active scan first");
        }
        if (!std::isfinite(velocity.linear_velocity) ||
            !std::isfinite(velocity.angular_velocity)){
            throw std::invalid_argument("Manual velocities must be finite");
        }
        if (std::abs(velocity.linear_velocity) > max_manual_linear_speed ||
            std::abs(velocity.angular_velocity) > max_manual_angular_speed){
            throw std::invalid_argument("Manual velocity exceeds 5 scene units/s or 2*pi rad/s");
        }

        session_->clearNavigation();
        session_->manual_velocity = velocity;
        session_->control_mode = ControlMode::Manual;
    }

    void SimulationRunner::stop(){
        session_->robot.stop();
        session_->manual_velocity = {};
        session_->clearNavigation();
        session_->control_mode = ControlMode::Idle;
        if (scan_status_ == ScanStatus::Scanning){
            scan_status_ = ScanStatus::Cancelled;
        }
        if (session_->exploration_status == ExplorationStatus::Exploring){
            session_->exploration_status = ExplorationStatus::Cancelled;
        }
    }

    void SimulationRunner::startScan(){
        if (session_->stopped || session_->control_mode == ControlMode::Navigation || 
            session_->control_mode == ControlMode::Scanning){
            throw(std::logic_error("Session stopped or in navigation/scanning mode"));
        }
        double sample_angle = scan_settings_.sample_angle;
        double angular_speed = scan_settings_.angular_speed;
        double resolution = scan_settings_.resolution;
        RotationScan rotation_scan(sample_angle, angular_speed, config_.dt);
        observe(resolution);
        session_->clearNavigation();
        session_->robot.stop();
        scan_status_ = ScanStatus::Scanning;
        session_->control_mode = ControlMode::Scanning;
        session_->scan = rotation_scan;
    }

    MappingMeasurement SimulationRunner::observe(double resolution){
        if (session_->stopped){
            throw std::logic_error("Session stopped! Reset required.");
        }
        if (session_->observed_grid &&
            session_->observed_grid->getResolution() != resolution){
            throw std::invalid_argument("Observed grid resolution cannot change");
        }
        const OccupancyMapper mapper;
        const MappingMeasurement measurement = session_->simulation->getMappingMeasurement(
            forwardSensorId(session_->robot));
        if (!session_->observed_grid){
            ObservedGrid grid(resolution);
            mapper.seedKnownSafeFootprint(grid, session_->robot.getPose(),
                session_->robot.getSize());
            mapper.integrate(grid, measurement);
            session_->observed_grid = std::move(grid);
        }
        else{
            mapper.integrate(*session_->observed_grid, measurement);
        }
        return measurement;
    }

    const ObservedGrid& SimulationRunner::getObservedGrid() const{
        if (!session_->observed_grid){
            throw std::logic_error("No observed grid yet");
        }
        return *session_->observed_grid;
    }

    SimulationUpdate SimulationRunner::update(){
        if (session_->stopped){
            throw std::logic_error("Session stopped! Reset required.");
        }
        if (session_->navigation_status == NavigationStatus::GoalReached){
            throw std::logic_error("Navigation goal reached; submit a new goal or reset.");
        }
        if (session_->navigation_status == NavigationStatus::Failed){
            throw std::logic_error("Navigation step limit reached; submit a new goal or reset.");
        }
        const Velocity previous_velocity = session_->robot.getVelocity();
        const std::size_t previous_waypoint = session_->next_waypoint;
        const NavigationStatus previous_status = session_->navigation_status;

        if (session_->control_mode == ControlMode::Navigation){
            const Pose pose = session_->robot.getPose();
            while (session_->next_waypoint < session_->navigation_path.size()){
                const Point waypoint = session_->navigation_path[session_->next_waypoint];
                if (std::hypot(waypoint.x - pose.x, waypoint.y - pose.y) > 1e-8) break;
                ++session_->next_waypoint;
            }
            if (session_->next_waypoint == session_->navigation_path.size()){
                session_->navigation_status = NavigationStatus::GoalReached;
                session_->robot.stop();
            }
            else{
                const Point waypoint = session_->navigation_path[session_->next_waypoint];
                const double dx = waypoint.x - pose.x;
                const double dy = waypoint.y - pose.y;
                const double error = std::atan2(std::sin(std::atan2(dy, dx) - pose.theta),
                    std::cos(std::atan2(dy, dx) - pose.theta));
                if (std::abs(error) > 1e-10){
                    const double turn = std::min(pi / 2.0, std::abs(error) / config_.dt);
                    session_->robot.setVelocity(0.0, std::copysign(turn, error));
                }
                else{
                    const double speed = std::min(std::abs(config_.robot.velocity.linear_velocity),
                        std::hypot(dx, dy) / config_.dt);
                    session_->robot.setVelocity(speed, 0.0);
                }
            }
        }
        else if (session_->control_mode == ControlMode::Reactive){
            Velocity initial_velocity = config_.robot.velocity;
            session_->robot.setVelocity(initial_velocity.linear_velocity, initial_velocity.angular_velocity);
            Velocity controller_velocity = session_->controller->calculateVelocity(session_->robot,
                session_->environment, config_.ray_count);
            session_->robot.setVelocity(controller_velocity.linear_velocity,
                controller_velocity.angular_velocity);
        }
        else if (session_->control_mode == ControlMode::Manual){
            const Velocity& command = session_->manual_velocity;
            session_->robot.setVelocity(command.linear_velocity, command.angular_velocity);
        }
        else if (session_->control_mode == ControlMode::Scanning){
            double angular_velocity = session_->scan->nextAngularVelocity();
            session_->robot.setVelocity(0.0, angular_velocity);
        }
        else if (session_->control_mode == ControlMode::Idle){
            session_->robot.stop();
        }
        SimulationUpdate update;
        try{
            update = session_->simulation->update();
        } catch (const std::invalid_argument&){
            session_->robot.setVelocity(previous_velocity.linear_velocity,
                previous_velocity.angular_velocity);
            session_->next_waypoint = previous_waypoint;
            session_->navigation_status = previous_status;
            throw;
        }
        session_->last_update = update;
        if (!update.step_accepted){
            session_->stopped = true;
            if (session_->navigation_status == NavigationStatus::FollowingPath){
                session_->navigation_status = NavigationStatus::Blocked;
            }
            if (scan_status_ == ScanStatus::Scanning){
                scan_status_ = ScanStatus::Blocked;
            }
        }
        else if (session_->navigation_status == NavigationStatus::FollowingPath){
            ++session_->navigation_steps;
            const Point goal = session_->navigation_path.back();
            const Pose pose = session_->robot.getPose();
            if (std::hypot(goal.x - pose.x, goal.y - pose.y) <= goal_tolerance){
                session_->navigation_status = NavigationStatus::GoalReached;
                session_->robot.stop();
            }
            else if (session_->navigation_steps >= session_->max_navigation_steps){
                session_->navigation_status = NavigationStatus::Failed;
                session_->robot.stop();
            }
        }
        if(update.step_accepted){
            OccupancyMapper mapper;
            if(session_->observed_grid){
                try{
                    mapper.seedKnownSafeFootprint(*session_->observed_grid,
                                                  session_->robot.getPose(),
                                                  session_->robot.getSize());
                }
                catch(const std::length_error&){

                }
            }
        }
        if (update.step_accepted && session_->control_mode == ControlMode::Scanning){
            bool is_sample_point = session_->scan->advance();
            if (is_sample_point){
                try{
                    observe(scan_settings_.resolution);
                }
                catch(const std::length_error&){
                    scan_status_ = ScanStatus::Failed;
                    session_->control_mode = ControlMode::Idle;
                    session_->robot.stop();
                }
            }
            if (session_->scan->isComplete()){
                scan_status_ = ScanStatus::Complete;
                session_->control_mode = ControlMode::Idle;
                session_->robot.stop();
            }
        }
        if(update.step_accepted && (session_->control_mode == ControlMode::Manual || 
            session_->control_mode == ControlMode::Navigation) && session_->observed_grid){
            OccupancyMapper mapper;
            for(std::size_t id = 0; id <= session_->robot.getDistanceSensors().size()-1; id++){
                try{
                    MappingMeasurement measurement = session_->simulation->getMappingMeasurement(id);
                    mapper.integrate(*session_->observed_grid, measurement);
                }
                catch(const std::length_error &){}
            }
        }
        if(update.step_accepted && session_->route.source == MapSource::Observed && 
            session_->navigation_status == NavigationStatus::FollowingPath && session_->observed_grid){
                std::size_t current_revision = session_->observed_grid->getRevision();
                if(session_->route.checked_revision != current_revision){
                    session_->route.checked_revision = current_revision;
                    OccupancyGrid occupancy_grid = OccupancyGrid::fromObservedGrid(*session_->observed_grid,
                    session_->robot.getSize(), session_->route.safety_margin);
                    for(std::size_t i = session_->next_waypoint; 
                        i < session_->navigation_path.size(); i++){
                        SquareId waypoint_id = occupancy_grid.getSquareId(session_->navigation_path[i]);
                        if(occupancy_grid.isOccupied(waypoint_id)){
                            session_->navigation_status = NavigationStatus::Blocked;
                            session_->robot.stop();
                            break;
                        }
                    }
                }
            }
        if (!update.step_accepted ||
            (session_->control_mode == ControlMode::Navigation &&
                session_->navigation_status != NavigationStatus::FollowingPath)){
            session_->control_mode = ControlMode::Idle;
        }
        advanceExploration(update.step_accepted);
        return update;
    }

    std::vector<Point> SimulationRunner::navigateTo(const Point& goal, int cells_per_side,
        double safety_margin, std::size_t max_steps, MapSource map_source){
        if (session_->stopped){
            throw std::logic_error("Session stopped! Reset required.");
        }
        if (session_->control_mode == ControlMode::Scanning){
            throw std::logic_error("Navigation requires cancelling the active scan first");
        }
        if (session_->exploration_status == ExplorationStatus::Exploring &&
            session_->control_mode == ControlMode::Navigation){
            throw std::logic_error("Navigation requires cancelling the active exploration first");
        }
        if (config_.robot.velocity.linear_velocity == 0.0){
            throw std::invalid_argument("Navigation requires a nonzero configured linear speed");
        }
        if (max_steps == 0 || max_steps > 1000000){
            throw std::invalid_argument("Navigation step limit must be between 1 and 1000000");
        }
        std::optional<OccupancyGrid> observed_snapshot;
        if (map_source == MapSource::Observed){
            if(!session_->observed_grid){
                throw std::logic_error("No observed map exists");
            }
            observed_snapshot = OccupancyGrid::fromObservedGrid(*session_->observed_grid,
                session_->robot.getSize(), safety_margin);
        }
        else if (!session_->occupancy_grid || session_->grid_cells_per_side != cells_per_side ||
            session_->grid_safety_margin != safety_margin){
            OccupancyGrid rebuilt(session_->environment, session_->robot,
                cells_per_side, safety_margin);
            session_->occupancy_grid = std::move(rebuilt);
            session_->grid_cells_per_side = cells_per_side;
            session_->grid_safety_margin = safety_margin;
        }
        const OccupancyGrid& grid = observed_snapshot ?
            *observed_snapshot : *session_->occupancy_grid;
        const Pose pose = session_->robot.getPose();
        SquareId start = grid.getSquareId({pose.x, pose.y});
        if (session_->exploration_status == ExplorationStatus::Exploring && grid.isOccupied(start)){
            const std::optional<SquareId> safe = nearestSafeCell(grid, {pose.x, pose.y});
            if (safe){
                start = *safe;
            }
        }
        const SquareId destination = grid.getSquareId(goal);
        const std::vector<SquareId> cells = planPath(grid, start, destination);
        if (cells.empty()){
            throw std::runtime_error("No path to destination");
        }
        std::vector<Point> waypoints;
        waypoints.reserve(cells.size() + 1);
        for (SquareId cell : cells){
            waypoints.push_back(grid.getSquareCentre(cell));
        }
        waypoints.push_back(goal);
        session_->navigation_path = std::move(waypoints);
        session_->route.source = map_source;
        session_->route.safety_margin = safety_margin;
        if(session_->observed_grid){
            session_->route.checked_revision = session_->observed_grid->getRevision();
        }

        session_->next_waypoint = 0;
        session_->navigation_steps = 0;
        session_->max_navigation_steps = max_steps;
        session_->navigation_status = std::hypot(goal.x - pose.x, goal.y - pose.y) <= goal_tolerance ?
            NavigationStatus::GoalReached : NavigationStatus::FollowingPath;
        session_->control_mode = session_->navigation_status == NavigationStatus::FollowingPath ?
            ControlMode::Navigation : ControlMode::Idle;
        if (session_->navigation_status == NavigationStatus::GoalReached){
            session_->robot.stop();
        }
        return session_->navigation_path;
    }

    NavigationStatus SimulationRunner::getNavigationStatus() const{
        return session_->navigation_status;
    }

    const std::vector<Point>& SimulationRunner::getNavigationPath() const{
        return session_->navigation_path;
    }

    const std::vector<Pose>& SimulationRunner::getTrajectory() const{
        return session_->robot.getTrajectory();
    }

    std::size_t SimulationRunner::getActiveWaypointIndex() const{
        if (session_->navigation_status == NavigationStatus::GoalReached){
            return session_->navigation_path.size();
        }
        std::size_t index = session_->next_waypoint;
        const Pose pose = session_->robot.getPose();
        while (index < session_->navigation_path.size()){
            const Point waypoint = session_->navigation_path[index];
            if (std::hypot(waypoint.x - pose.x, waypoint.y - pose.y) > 1e-8) break;
            ++index;
        }
        return index;
    }

    void SimulationRunner::reset(){
        session_ = std::make_unique<Session>(config_);
        scan_status_ = ScanStatus::Idle;
    }

    Pose SimulationRunner::getRobotPose() const {return session_->robot.getPose();}

    Velocity SimulationRunner::getRobotVelocity() const {return session_->robot.getVelocity();}

    std::size_t SimulationRunner::getSimulationStep() const {return session_->simulation->getSimulationStep();}

    double SimulationRunner::getSimulationTime() const {return session_->simulation->getSimulationTime();}

    bool SimulationRunner::isStopped() const {return session_->stopped;}
    
    SimulationSnapshot SimulationRunner::getSimulationSnapshot() const {
        return{
            session_->robot.getPose(),
            session_->robot.getVelocity(),
            session_->simulation->getSimulationStep(),
            session_->simulation->getSimulationTime(),
            session_->stopped,
            session_->last_update
        };
    }

    ExplorationStatus SimulationRunner::getExplorationStatus() const {return session_->exploration_status;}

    std::size_t SimulationRunner::getExplorationScanCount() const {return session_->exploration_scan_count;}

    void SimulationRunner::startExploration(const Point& goal, const ExplorationSettings& settings){
        validateExplorationRequest(goal, settings);
        if (std::abs(config_.robot.velocity.linear_velocity) < (0 + epsilon)){
            throw std::invalid_argument("Robot's linear velocity can't be equal to 0 in this mode.");
        }
        startScan();
        session_->exploration_status = ExplorationStatus::Exploring;
        session_->exploration_goal = goal;
        session_->exploration_scan_count = 1;
        session_->exploration_settings = settings;
        const Pose pose = session_->robot.getPose();
        session_->earlier_scan_positions = {{pose.x, pose.y}};
    }

    void SimulationRunner::advanceExploration(bool step_accepted){
        if(session_->exploration_status != ExplorationStatus::Exploring){
            return;
        }
        if(!step_accepted){
            session_->exploration_status = ExplorationStatus::GaveUp;
            return;
        }
        if (session_->control_mode == ControlMode::Navigation ||
            session_->control_mode == ControlMode::Scanning){
            return;
        }
        const Pose pose = session_->robot.getPose();
        const Point robot_position = {pose.x, pose.y};
        const auto giveUp = [this](){
            session_->clearNavigation();
            session_->exploration_status = ExplorationStatus::GaveUp;
        };
        const auto rescan = [&](){
            if (session_->exploration_scan_count >= session_->exploration_settings.max_scans){
                giveUp();
                return;
            }
            try{
                startScan();
                session_->earlier_scan_positions.push_back(robot_position);
                ++session_->exploration_scan_count;
            }
            catch (const std::length_error&){
                giveUp();
            }
        };
        switch (session_->navigation_status)
        {
        case NavigationStatus::Idle:{
            if (scan_status_ == ScanStatus::Failed){
                giveUp();
                break;
            }
            bool goal_planned = false;
            try{
                navigateTo(session_->exploration_goal, exploration_cells_per_side,
                    session_->exploration_settings.safety_margin,
                    exploration_max_navigation_steps, exploration_map_source);
                goal_planned = true;
                if (session_->navigation_status == NavigationStatus::GoalReached){
                    session_->exploration_status = ExplorationStatus::Reached;
                }
            }
            catch (const std::out_of_range&){}
            catch (const std::invalid_argument&){}
            catch (const std::runtime_error&){}
            if (!goal_planned){
                const OccupancyGrid grid = OccupancyGrid::fromObservedGrid(*session_->observed_grid,
                    session_->robot.getSize(), session_->exploration_settings.safety_margin);
                Point search_start = robot_position;
                if (grid.isOccupied(grid.getSquareId(robot_position))){
                    const std::optional<SquareId> safe = nearestSafeCell(grid, robot_position);
                    if (safe){
                        search_start = grid.getSquareCentre(*safe);
                    }
                }
                std::optional<Point> next_scanning_point = chooseExplorationSpot(*session_->observed_grid,
                session_->robot.getSize(), search_start, session_->exploration_goal,
                session_->earlier_scan_positions, session_->exploration_settings);
                if(next_scanning_point){
                    navigateTo(*next_scanning_point, exploration_cells_per_side,
                        session_->exploration_settings.safety_margin,
                        exploration_max_navigation_steps, exploration_map_source);
                    if (session_->navigation_status == NavigationStatus::GoalReached){
                        rescan();
                    }
                }
                else{
                    session_->exploration_status = ExplorationStatus::GaveUp;
                }
            }
            break;
        }
        case NavigationStatus::GoalReached:
            if (std::hypot(session_->exploration_goal.x - robot_position.x,
                    session_->exploration_goal.y - robot_position.y) <= goal_tolerance){
                session_->exploration_status = ExplorationStatus::Reached;
            }
            else{
                rescan();
            }
            break;
        case NavigationStatus::Blocked:
            rescan();
            break;
        case NavigationStatus::Failed:
            giveUp();
            break;
        default:
            break;
        }

    }

    SceneConfig SimulationRunner::getSceneConfig() const {return config_;}

    std::vector<SensorDescription> SimulationRunner::getSensorDescriptions() const {
        std::vector<SensorDescription> descriptions;
        const std::vector<DistanceSensor>& sensors = session_->robot.getDistanceSensors();
        for (DistanceSensorID id = 0; id < sensors.size(); ++id){
            const DistanceSensor& sensor = sensors[id];
            const double angle = mountAngle(sensor);
            const char* role = std::abs(angle) <= epsilon ? "front" :
                std::abs(angle) > pi / 2.0 + epsilon ? "rear" :
                angle > 0.0 ? "front_left" : "front_right";
            descriptions.push_back({
                id,
                role,
                sensor.getRelativeToRobotPose(),
                sensor.getSensorMinDistance(),
                sensor.getSensorMaxDistance(),
                sensor.getSensorFieldOfView()
            });
        }
        return descriptions;
    }
}//robot_simulation
