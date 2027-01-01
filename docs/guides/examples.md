# Real-World Examples and Use Cases

This document sketches how libgraph applies in various domains and industries.

The examples are sketches, not programs. They use application types and helper functions that this page does not define, such as `TerrainType` and `CalculateMovementCost`, so they do not compile as shown. The library calls in them are real. A cost type of the caller's that `Dijkstra` or `AStar` searches also needs a `CostTraits` specialization, which every such sketch but the first leaves out, and its default value must be the cost of a path with no edge: a member that `operator+` combines with `std::min` or `std::max` needs the value that leaves the other operand unchanged. [Advanced Features](advanced_features.md#multi-criteria-cost-types) shows both. A sketch that compares a floating-point member before another one finds a path that is the best in the first member up to rounding ([Custom Comparators](advanced_features.md#custom-comparators)). For complete programs, see the [Quick Start](../getting-started/quick_start.md) and the `sample/` folder.

An id is different for every state: the graph keeps one vertex for each id, so two states that share one are one vertex to it, without an error. A hash of a string or of several fields is not an id, because two values can share a hash. A state without a number of its own gets one from a table when it is made ([Advanced Features](advanced_features.md#custom-state-indexing)).

## Table of Contents

- [Game Development](#game-development)
- [Robotics and Motion Planning](#robotics-and-motion-planning)
- [GPS Navigation Systems](#gps-navigation-systems)
- [Network Analysis](#network-analysis)

## Game Development

### 1. NPC Pathfinding in 3D Environments

```cpp
#include "graph/graph.hpp"
#include "graph/search/astar.hpp"

struct GamePosition {
    float x, y, z;
    TerrainType terrain;
    
    int64_t GetId() const {
        // Discretize position for graph representation: 0.1 unit resolution.
        // Each coordinate keeps 20 bits, so two positions get different ids
        // only inside a cube of 104,857 units a side, centred on the origin.
        int64_t ix = static_cast<int64_t>(std::floor(x * 10)) & 0xFFFFF;
        int64_t iy = static_cast<int64_t>(std::floor(y * 10)) & 0xFFFFF;
        int64_t iz = static_cast<int64_t>(std::floor(z * 10)) & 0xFFFFF;
        return (iz << 40) | (iy << 20) | ix;
    }
    
    bool operator==(const GamePosition& other) const {
        return std::abs(x - other.x) < 0.05f && 
               std::abs(y - other.y) < 0.05f && 
               std::abs(z - other.z) < 0.05f;
    }
};

struct MovementCost {
    float time_seconds;
    float energy_cost;
    float stealth_penalty;
    
    bool operator<(const MovementCost& other) const {
        // Prioritize time, then energy, then stealth
        if (time_seconds != other.time_seconds) 
            return time_seconds < other.time_seconds;
        if (energy_cost != other.energy_cost) 
            return energy_cost < other.energy_cost;
        return stealth_penalty < other.stealth_penalty;
    }
    
    MovementCost operator+(const MovementCost& other) const {
        return {time_seconds + other.time_seconds,
                energy_cost + other.energy_cost,
                std::max(stealth_penalty, other.stealth_penalty)};  // Worst stealth
    }
};

namespace xmotion {
    template<>
    struct CostTraits<MovementCost> {
        static MovementCost infinity() {
            return {std::numeric_limits<float>::max(),
                   std::numeric_limits<float>::max(),
                   std::numeric_limits<float>::max()};
        }
    };
}

class NPCPathfinder {
private:
    Graph<GamePosition, MovementCost> world_graph_;
    SearchContext<GamePosition, MovementCost> context_;
    
public:
    NPCPathfinder() {
        context_.Reserve(50000);  // Size the table for a large game world
    }
    
    std::vector<GamePosition> FindPath(const GamePosition& start, 
                                     const GamePosition& goal) {
        
        // The straight line at the base speed over the easiest terrain. No
        // edge of CalculateMovementCost() is cheaper for its length, so the
        // heuristic is consistent and the path is a cheapest one of the
        // graph, up to rounding.
        auto heuristic = [](const GamePosition& from, const GamePosition& to) -> MovementCost {
            float distance = std::sqrt(
                std::pow(from.x - to.x, 2) + 
                std::pow(from.y - to.y, 2) + 
                std::pow(from.z - to.z, 2)
            );
            
            return {distance / 5.0f,  // Base speed 5 units/second, penalty 1
                   distance,
                   0.0f};  // No stealth penalty in heuristic
        };
        
        return AStar::Search(world_graph_, context_, start, goal, heuristic);
    }
    
    void BuildWorldGraph(const GameWorld& world) {
        // Build navigation mesh-based graph, without the edges of an earlier world
        world_graph_.ClearAll();
        // A context keeps an entry for every vertex id it has met
        context_.Clear();
        
        for (const auto& navmesh_triangle : world.GetNavMesh()) {
            // Two centers in one 0.1 unit cell are one vertex, which keeps the
            // first. AddVertex() gives the vertex of the cell, so that a cost
            // is that between the positions the heuristic reads
            GamePosition center = world_graph_.AddVertex(navmesh_triangle.GetCenter())->state;
            
            // Connect to adjacent triangles
            for (const auto& adjacent : navmesh_triangle.GetAdjacent()) {
                GamePosition adj_center = world_graph_.AddVertex(adjacent.GetCenter())->state;
                
                MovementCost cost = CalculateMovementCost(center, adj_center);
                world_graph_.AddEdge(center, adj_center, cost);
            }
        }
    }
    
private:
    MovementCost CalculateMovementCost(const GamePosition& from, const GamePosition& to) {
        float distance = EuclideanDistance(from, to);
        float height_diff = std::abs(to.z - from.z);
        
        // Base movement time
        float time = distance / 5.0f;  // Base speed 5 units/second
        
        // Terrain penalties
        float terrain_penalty = 1.0f;
        if (to.terrain == TerrainType::WATER) terrain_penalty = 2.0f;
        else if (to.terrain == TerrainType::ROUGH) terrain_penalty = 1.5f;
        
        // Climbing penalty
        if (height_diff > 0.5f) {
            terrain_penalty *= (1.0f + height_diff);
        }
        
        return {time * terrain_penalty, 
               distance * terrain_penalty, 
               GetStealthPenalty(to.terrain)};
    }
};
```

### 2. Dynamic Quest System

```cpp
struct QuestNode {
    std::string quest_id;
    QuestType type;
    std::vector<std::string> prerequisites;
    int level_requirement;
    float estimated_time_hours;
    
    int64_t number;  // one for each quest, given when it is loaded

    int64_t GetId() const {
        return number;  // not a hash of quest_id: two strings can share a hash
    }
};

class QuestManager {
private:
    Graph<QuestNode> quest_graph_;
    
public:
    // A path passes through one prerequisite of each quest. For a quest that
    // needs several, order all of its prerequisites instead, for example with
    // a topological sort.
    std::vector<QuestNode> FindOptimalQuestPath(const PlayerState& player,
                                               const QuestNode& target_quest) {
        
        // Create temporary start node representing player's current state
        QuestNode player_state{
            "PLAYER_CURRENT", 
            QuestType::NONE, 
            {}, 
            player.level, 
            0.0f,
            kPlayerStateNumber  // a number no quest has
        };
        
        // Build dynamic graph including only achievable quests
        Graph<QuestNode> dynamic_graph = BuildAchievableGraph(player);
        dynamic_graph.AddVertex(player_state);
        
        // Connect player state to all immediately available quests
        for (const auto& quest : GetImmediatelyAvailable(player)) {
            dynamic_graph.AddEdge(player_state, quest, quest.estimated_time_hours);
        }
        
        SearchContext<QuestNode> context;
        return Dijkstra::Search(dynamic_graph, context, player_state, target_quest);
    }
    
private:
    Graph<QuestNode> BuildAchievableGraph(const PlayerState& player) {
        Graph<QuestNode> graph;
        
        // Add all potentially achievable quests
        for (const auto& quest : all_quests_) {
            if (quest.level_requirement <= player.level + 5) {  // Within reasonable level range
                graph.AddVertex(quest);
            }
        }
        
        // Connect quests based on prerequisites and logical progression
        for (const auto& quest : graph.vertices()) {
            for (const auto& other_quest : graph.vertices()) {
                if (CanProgressTo(quest.state, other_quest.state)) {
                    float cost = CalculateQuestTransitionCost(quest.state, 
                                                            other_quest.state);
                    graph.AddEdge(quest.state, other_quest.state, cost);
                }
            }
        }
        
        return graph;
    }
};
```

## Robotics and Motion Planning

### 1. Industrial Robot Path Planning

```cpp
struct RobotJointState {
    std::array<double, 6> joint_angles;  // 6-DOF robot arm
    double timestamp;
    
    int64_t GetId() const {
        // Each joint angle in [-pi, pi) becomes one of 1024 steps of about
        // 0.006 rad, and the six step numbers fill 60 bits of the id.
        // A finer grid does not fit an int64_t: number such states from a
        // table as they are made.
        const double kPi = 3.14159265358979323846;
        int64_t id = 0;
        for (size_t i = 0; i < 6; ++i) {
            int64_t step = static_cast<int64_t>(
                std::floor((joint_angles[i] + kPi) / (2 * kPi) * 1024));
            step = std::max<int64_t>(0, std::min<int64_t>(step, 1023));
            id = id * 1024 + step;
        }
        return id;
    }
};

struct MotionCost {
    double time_seconds;
    double energy_joules;
    double smoothness_penalty;  // Penalize jerky movements
    
    bool operator<(const MotionCost& other) const {
        // Prioritize safety (smoothness), then time, then energy
        if (smoothness_penalty != other.smoothness_penalty)
            return smoothness_penalty < other.smoothness_penalty;
        if (time_seconds != other.time_seconds)
            return time_seconds < other.time_seconds;
        return energy_joules < other.energy_joules;
    }
    
    MotionCost operator+(const MotionCost& other) const {
        return {time_seconds + other.time_seconds,
               energy_joules + other.energy_joules,
               smoothness_penalty + other.smoothness_penalty};
    }
};

class RobotMotionPlanner {
private:
    Graph<RobotJointState, MotionCost> configuration_space_;
    CollisionChecker collision_checker_;
    
public:
    std::vector<RobotJointState> PlanMotion(const RobotJointState& start,
                                          const RobotJointState& goal) {
        
        // No plan starts or ends in a collision
        if (!IsCollisionFree(start) || !IsCollisionFree(goal)) return {};
        
        // Build a probabilistic roadmap of the configuration space
        BuildConfigurationSpace(start, goal);
        
        // Use A* with joint-space heuristic: the cost of one straight motion
        // as CalculateMotionCost() gives it, without the smoothness penalty.
        // The largest joint distance and the total joint distance both obey
        // the triangle inequality, so the heuristic is consistent, up to
        // rounding.
        auto heuristic = [this](const RobotJointState& from, const RobotJointState& to) -> MotionCost {
            double largest_angular_distance = 0;
            double total_angular_distance = 0;
            for (size_t i = 0; i < 6; ++i) {
                double angular_diff = std::abs(from.joint_angles[i] - to.joint_angles[i]);
                largest_angular_distance = std::max(largest_angular_distance, angular_diff);
                total_angular_distance += angular_diff;
            }
            
            return {largest_angular_distance / GetMaxJointVelocity(),
                   total_angular_distance * GetAverageJointInertia(),
                   0.0};  // No smoothness in heuristic
        };
        
        SearchContext<RobotJointState, MotionCost> context;
        auto path = AStar::Search(configuration_space_, context, start, goal, heuristic);
        
        return SmoothPath(path);  // Post-process for smoother motion
    }
    
private:
    bool IsCollisionFree(const RobotJointState& state) const {
        // Check collision with workspace obstacles
        CartesianPose end_effector = ForwardKinematics(state);
        return collision_checker_.IsValid(end_effector);
    }
    
    void BuildConfigurationSpace(const RobotJointState& start, const RobotJointState& goal) {
        // An edge of an earlier call may cross an obstacle that is new
        configuration_space_.ClearAll();
        
        // The start, the goal and random samples are the vertices. Two
        // samples with the same step numbers are one vertex, which keeps the
        // first. The second is left out here too, so that the cost of an edge
        // is that between the states the heuristic reads. A goal with the
        // step numbers of the start is the start: the path is that one state.
        std::vector<RobotJointState> samples;
        auto add_sample = [&](const RobotJointState& sample) {
            if (configuration_space_.AddVertexWithResult(sample).second) {
                samples.push_back(sample);
            }
        };
        add_sample(start);
        add_sample(goal);
        
        // Generate collision-free samples
        for (int i = 0; i < 1000; ++i) {
            RobotJointState sample = GenerateRandomState();
            if (IsCollisionFree(sample)) {
                add_sample(sample);
            }
        }
        
        // Connect nearby configurations. IsLocallyConnectable() also has to
        // check that the motion between the two is free of collisions
        for (size_t i = 0; i < samples.size(); ++i) {
            for (size_t j = i + 1; j < samples.size(); ++j) {
                if (IsLocallyConnectable(samples[i], samples[j])) {
                    // The penalty may differ between the two directions
                    configuration_space_.AddEdge(samples[i], samples[j],
                                                 CalculateMotionCost(samples[i], samples[j]));
                    configuration_space_.AddEdge(samples[j], samples[i],
                                                 CalculateMotionCost(samples[j], samples[i]));
                }
            }
        }
    }
    
    MotionCost CalculateMotionCost(const RobotJointState& from, const RobotJointState& to) {
        // Calculate actual motion cost considering dynamics
        double max_angular_velocity = 0;
        double total_angular_distance = 0;
        
        for (size_t i = 0; i < 6; ++i) {
            double angular_diff = std::abs(to.joint_angles[i] - from.joint_angles[i]);
            max_angular_velocity = std::max(max_angular_velocity, angular_diff);
            total_angular_distance += angular_diff;
        }
        
        // Time limited by slowest joint
        double time = max_angular_velocity / GetMaxJointVelocity();
        
        // Energy proportional to total movement
        double energy = total_angular_distance * GetAverageJointInertia();
        
        // Smoothness penalty for large accelerations
        double smoothness = CalculateSmoothnessPenalty(from, to);
        
        return {time, energy, smoothness};
    }
};
```

### 2. Multi-Robot Coordination

```cpp
struct MultiRobotState {
    std::vector<RobotPose> robot_positions;
    double timestamp;
    
    int64_t number;  // given by the planner as it makes the state

    int64_t GetId() const {
        // The poses of several robots do not fit one int64_t, and a hash of
        // them is not an id: two states can share a hash
        return number;
    }
    
    bool IsValidConfiguration() const {
        // Check inter-robot collisions and workspace constraints
        for (size_t i = 0; i < robot_positions.size(); ++i) {
            for (size_t j = i + 1; j < robot_positions.size(); ++j) {
                if (RobotsCollide(robot_positions[i], robot_positions[j])) {
                    return false;
                }
            }
        }
        return true;
    }
};

class MultiRobotPlanner {
private:
    Graph<MultiRobotState, double> composite_state_space_;
    size_t num_robots_;
    
public:
    // Each MultiRobotState has the position of this many robots
    explicit MultiRobotPlanner(size_t num_robots) : num_robots_(num_robots) {}
    
    std::vector<MultiRobotState> PlanCoordinatedMotion(
        const MultiRobotState& start,
        const MultiRobotState& goal) {
        
        // Build composite state space (exponentially complex!)
        BuildCompositeStateSpace(start, goal);
        
        // Use prioritized planning for scalability
        return PrioritizedPlanning(start, goal);
    }
    
private:
    std::vector<MultiRobotState> PrioritizedPlanning(
        const MultiRobotState& start,
        const MultiRobotState& goal) {
        
        std::vector<std::vector<RobotPose>> individual_paths(num_robots_);
        
        // Plan for each robot in priority order
        for (size_t robot_id = 0; robot_id < num_robots_; ++robot_id) {
            Graph<RobotPose> single_robot_graph = BuildSingleRobotGraph(robot_id);
            
            // Add temporal constraints from previously planned robots
            ApplyTemporalConstraints(single_robot_graph, individual_paths, robot_id);
            
            SearchContext<RobotPose> context;
            individual_paths[robot_id] = Dijkstra::Search(
                single_robot_graph, 
                context,
                start.robot_positions[robot_id],
                goal.robot_positions[robot_id]
            );
            
            // Without a path this robot stays where it is, and the robots
            // planned after it would not know: there is no plan for all
            if (individual_paths[robot_id].empty()) {
                return {};
            }
        }
        
        // Combine individual paths into coordinated trajectory
        return CombinePaths(individual_paths);
    }
    
    void ApplyTemporalConstraints(Graph<RobotPose>& graph,
                                const std::vector<std::vector<RobotPose>>& existing_paths,
                                size_t current_robot) {
        
        // Remove states that would cause collisions with already-planned robots
        std::vector<RobotPose> states_to_remove;
        
        for (const auto& vertex : graph.vertices()) {
            RobotPose current_pose = vertex.state;
            
            // Check collision with all previously planned robots at all times
            for (size_t other_robot = 0; other_robot < current_robot; ++other_robot) {
                for (size_t time_step = 0; time_step < existing_paths[other_robot].size(); ++time_step) {
                    if (RobotsCollide(current_pose, existing_paths[other_robot][time_step])) {
                        states_to_remove.push_back(current_pose);
                        break;
                    }
                }
            }
        }
        
        // Remove collision states
        for (const auto& state : states_to_remove) {
            graph.RemoveVertex(state);
        }
    }
};
```

## GPS Navigation Systems

### 1. Multi-Modal Transportation Planning

```cpp
struct TransportationNode {
    double latitude, longitude;
    TransportMode mode;  // WALKING, DRIVING, PUBLIC_TRANSIT, CYCLING
    std::string node_id;
    
    int64_t number;  // one for each node, given when it is loaded

    int64_t GetId() const {
        return number;  // not a hash of node_id: two strings can share a hash
    }
};

struct TravelCost {
    double time_minutes;
    double monetary_cost;
    double environmental_impact;  // CO2 equivalent
    double discomfort;            // 0.0 = most comfortable; a route adds up its legs
    
    bool operator<(const TravelCost& other) const {
        // User-customizable priority weights
        double this_score = time_minutes * time_weight + 
                           monetary_cost * cost_weight +
                           environmental_impact * env_weight +
                           discomfort * comfort_weight;
                           
        double other_score = other.time_minutes * time_weight + 
                            other.monetary_cost * cost_weight +
                            other.environmental_impact * env_weight +
                            other.discomfort * comfort_weight;
                            
        return this_score < other_score;
    }
    
    TravelCost operator+(const TravelCost& other) const {
        return {time_minutes + other.time_minutes,
               monetary_cost + other.monetary_cost,
               environmental_impact + other.environmental_impact,
               discomfort + other.discomfort};
    }
    // Every member adds up and every weight is positive or zero, so the
    // score of a sum is the sum of the scores: addition keeps the order,
    // which a search needs. A member combined with std::min or std::max
    // would not keep it under a weighted score. At least one weight must be
    // positive, and each member of CostTraits<TravelCost>::infinity() the
    // largest finite value, because zero times an infinite member is NaN.
    // Otherwise a search can report no path where there is one.
    
    static double time_weight, cost_weight, env_weight, comfort_weight;
};

class MultiModalNavigator {
private:
    Graph<TransportationNode, TravelCost> transportation_network_;
    TrafficService traffic_service_;
    TransitService transit_service_;
    
public:
    std::vector<TransportationNode> FindOptimalRoute(
        const TransportationNode& origin,
        const TransportationNode& destination,
        const UserPreferences& preferences) {
        
        // Update weights based on user preferences
        TravelCost::time_weight = preferences.time_priority;
        TravelCost::cost_weight = preferences.cost_priority;
        TravelCost::env_weight = preferences.environmental_priority;
        TravelCost::comfort_weight = preferences.comfort_priority;
        
        // Update graph with real-time information
        UpdateWithRealTimeData();
        
        // Use A* with multi-criteria heuristic
        auto heuristic = [](const TransportationNode& from, 
                                       const TransportationNode& to) -> TravelCost {
            double distance_km = HaversineDistance(from.latitude, from.longitude,
                                                 to.latitude, to.longitude);
            
            // Estimate based on fastest transportation mode available. An
            // edge of the network that is faster than the fastest of these
            // speeds can make it inconsistent.
            double driving_time = distance_km / 50.0 * 60;  // 50 km/h average, convert to minutes
            double transit_time = distance_km / 30.0 * 60;  // 30 km/h average for transit
            double walking_time = distance_km / 5.0 * 60;   // 5 km/h walking speed
            
            double min_time = std::min({driving_time, transit_time, walking_time});
            
            return {min_time, 0.0, 0.0, 0.0};  // Optimistic estimate
        };
        
        SearchContext<TransportationNode, TravelCost> context;
        return AStar::Search(transportation_network_, context, origin, destination, heuristic);
    }
    
private:
    void UpdateWithRealTimeData() {
        // Update edge costs with current traffic conditions
        for (const auto& vertex : transportation_network_.vertices()) {
            TransportationNode current = vertex.state;
            
            for (const auto& edge : vertex.edges_to) {
                TransportationNode next = edge.dst->state;
                
                // Get real-time cost based on transportation mode
                TravelCost updated_cost = edge.cost;
                
                if (current.mode == TransportMode::DRIVING) {
                    // Update with traffic data
                    double traffic_factor = traffic_service_.GetTrafficFactor(current, next);
                    updated_cost.time_minutes *= traffic_factor;
                }
                else if (current.mode == TransportMode::PUBLIC_TRANSIT) {
                    // Update with transit delays
                    auto delays = transit_service_.GetDelays(current, next);
                    updated_cost.time_minutes += delays.average_delay_minutes;
                }
                
                // Update edge in graph (simplified - actual implementation would need edge modification)
                // This demonstrates the concept
            }
        }
    }
};
```

### 2. Dynamic Route Optimization with Traffic

```cpp
class DynamicNavigationSystem {
private:
    Graph<GeoPoint, TrafficAwareCost> road_network_;
    TrafficPredictor traffic_predictor_;

    // One layer of the time-expanded graph every 5 minutes, for 3 hours
    const std::chrono::minutes time_resolution_{5};
    const std::chrono::hours max_duration_{3};
    
public:
    std::vector<GeoPoint> FindOptimalRouteWithTraffic(
        const GeoPoint& start,
        const GeoPoint& destination,
        const TimePoint& departure_time) {
        
        // Build time-expanded graph for traffic prediction
        Graph<TimedGeoPoint, TrafficAwareCost> time_expanded_graph = 
            BuildTimeExpandedGraph(departure_time);
        
        TimedGeoPoint timed_start{start, departure_time};

        // The destination may be reached in any time layer, so each layer
        // holds a goal. One goal stamped with one time would ask for an
        // arrival at exactly that time.
        std::vector<TimedGeoPoint> timed_destinations;
        for (auto time = departure_time; time < departure_time + max_duration_;
             time += time_resolution_) {
            timed_destinations.push_back(TimedGeoPoint{destination, time});
        }
        
        auto heuristic = [](const TimedGeoPoint& from, const TimedGeoPoint& to) -> TrafficAwareCost {
            double distance = HaversineDistance(from.location.latitude, from.location.longitude,
                                              to.location.latitude, to.location.longitude);
            
            // Travel time at the free-flow speed. An edge of the graph that
            // is faster than this speed can make it inconsistent.
            double free_flow_time = distance / 60.0;  // 60 km/h
            
            return {free_flow_time, 0.0, 0.0};
        };
        
        SearchContext<TimedGeoPoint, TrafficAwareCost> context;
        auto found = AStar::SearchMultiGoal(time_expanded_graph, context, timed_start,
                                            timed_destinations, heuristic);
        
        // Extract geographical path; it is empty if no layer's goal was reached
        std::vector<GeoPoint> result;
        for (const auto& timed_point : found.path) {
            result.push_back(timed_point.location);
        }
        
        return result;
    }
    
    // Re-route dynamically based on updated traffic conditions
    std::vector<GeoPoint> DynamicReRoute(const std::vector<GeoPoint>& current_path,
                                       const GeoPoint& current_position,
                                       size_t current_waypoint_index) {
        
        // Check if significant traffic changes have occurred
        bool should_reroute = false;
        for (size_t i = current_waypoint_index; i + 1 < current_path.size(); ++i) {
            auto current_cost = GetCurrentTravelCost(current_path[i], current_path[i + 1]);
            auto predicted_cost = GetPredictedCost(current_path[i], current_path[i + 1]);
            
            if (current_cost.travel_time > predicted_cost.travel_time * 1.5) {
                should_reroute = true;
                break;
            }
        }
        
        if (should_reroute) {
            auto route = FindOptimalRouteWithTraffic(current_position, 
                                                     current_path.back(), 
                                                     std::chrono::system_clock::now());
            // Empty if no layer's goal was reached, as from a position that is
            // not a point of the road network
            if (!route.empty()) return route;
        }
        
        return current_path;  // Keep existing route
    }
    
private:
    Graph<TimedGeoPoint, TrafficAwareCost> BuildTimeExpandedGraph(const TimePoint& start_time) {
        Graph<TimedGeoPoint, TrafficAwareCost> graph;
        
        // Create the time layers
        for (auto time = start_time; time < start_time + max_duration_; time += time_resolution_) {
            // Add all geographical points at this time
            for (const auto& vertex : road_network_.vertices()) {
                GeoPoint geo_point = vertex.state;
                TimedGeoPoint timed_point{geo_point, time};
                graph.AddVertex(timed_point);
            }
        }
        
        // Connect time layers with predicted travel costs
        ConnectTimeLayers(graph, start_time, time_resolution_);
        
        return graph;
    }
};
```

## Network Analysis

### 1. Computer Network Routing

```cpp
struct NetworkNode {
    std::string ip_address;
    NodeType type;  // ROUTER, SWITCH, HOST
    double cpu_load;
    double available_bandwidth_mbps;
    
    int64_t number;  // one for each node, given when it is loaded

    int64_t GetId() const {
        return number;  // not a hash of ip_address: two strings can share a hash
    }
};

struct NetworkCost {
    double latency_ms;
    double bandwidth_utilization;  // 0.0 to 1.0 for one link; a route adds up its links
    double failure_risk;           // 1.0 - reliability for one link; a route adds up its links
    int hop_count;
    
    bool operator<(const NetworkCost& other) const {
        // Multi-objective optimization for network routing
        double this_score = latency_ms * 0.4 + 
                           bandwidth_utilization * 100 * 0.3 +
                           failure_risk * 100 * 0.2 +
                           hop_count * 10.0 * 0.1;
                           
        double other_score = other.latency_ms * 0.4 + 
                            other.bandwidth_utilization * 100 * 0.3 +
                            other.failure_risk * 100 * 0.2 +
                            other.hop_count * 10.0 * 0.1;
                            
        return this_score < other_score;
    }
    
    NetworkCost operator+(const NetworkCost& other) const {
        return {latency_ms + other.latency_ms,
               bandwidth_utilization + other.bandwidth_utilization,
               failure_risk + other.failure_risk,
               hop_count + other.hop_count};
    }
    // Every member adds up, so addition keeps the order of the scores. The
    // bottleneck or the weakest link of a route, taken with std::max or
    // std::min, would not keep it.
};

class NetworkRoutingEngine {
private:
    Graph<NetworkNode, NetworkCost> network_topology_;
    NetworkMonitor monitor_;
    
public:
    std::vector<NetworkNode> FindOptimalRoute(const NetworkNode& source,
                                            const NetworkNode& destination,
                                            const QoSRequirements& qos) {
        
        // Update network state with current measurements
        UpdateNetworkState();
        
        // Apply QoS constraints by removing unsuitable edges
        Graph<NetworkNode, NetworkCost> constrained_graph = 
            ApplyQoSConstraints(network_topology_, qos);
        
        SearchContext<NetworkNode, NetworkCost> context;
        return Dijkstra::Search(constrained_graph, context, source, destination);
    }
    
    // Find paths that share no link, at most num_paths of them. Each takes the
    // cheapest path that is left, so it can miss a set of paths that exists;
    // Suurballe's algorithm finds two whenever there are two. The paths may
    // share a node, whose failure breaks them all.
    std::vector<std::vector<NetworkNode>> FindDisjointPaths(
        const NetworkNode& source,
        const NetworkNode& destination,
        size_t num_paths) {
        
        std::vector<std::vector<NetworkNode>> paths;
        if (source.GetId() == destination.GetId()) return paths;  // No link to share
        Graph<NetworkNode, NetworkCost> working_graph = network_topology_;
        
        for (size_t i = 0; i < num_paths; ++i) {
            SearchContext<NetworkNode, NetworkCost> context;
            auto path = Dijkstra::Search(working_graph, context, source, destination);
            
            if (path.empty()) break;  // No path without the links used so far
            
            paths.push_back(path);
            
            // Remove edges used in this path to find disjoint paths
            for (size_t j = 0; j < path.size() - 1; ++j) {
                working_graph.RemoveEdge(path[j], path[j + 1]);
                working_graph.RemoveEdge(path[j + 1], path[j]);  // Bidirectional
            }
        }
        
        return paths;
    }
    
private:
    void UpdateNetworkState() {
        // Update edge costs based on current network conditions
        for (const auto& vertex : network_topology_.vertices()) {
            NetworkNode current = vertex.state;
            
            for (const auto& edge : vertex.edges_to) {
                NetworkNode next = edge.dst->state;
                
                // Measure current link properties
                auto link_stats = monitor_.GetLinkStatistics(current.ip_address, next.ip_address);
                
                NetworkCost updated_cost = {
                    link_stats.current_latency_ms,
                    link_stats.bandwidth_utilization,
                    1.0 - link_stats.reliability_score,
                    1  // Single hop
                };
                
                // Update edge cost (simplified representation)
                // Real implementation would modify the graph structure
            }
        }
    }
    
    Graph<NetworkNode, NetworkCost> ApplyQoSConstraints(
        const Graph<NetworkNode, NetworkCost>& original_graph,
        const QoSRequirements& qos) {
        
        Graph<NetworkNode, NetworkCost> constrained_graph;
        
        // Copy vertices
        for (const auto& vertex : original_graph.vertices()) {
            constrained_graph.AddVertex(vertex.state);
        }
        
        // Copy edges that meet QoS requirements
        for (const auto& vertex : original_graph.vertices()) {
            for (const auto& edge : vertex.edges_to) {
                NetworkCost cost = edge.cost;
                
                if (cost.latency_ms <= qos.max_latency_ms &&
                    cost.bandwidth_utilization <= qos.max_utilization &&
                    cost.failure_risk <= 1.0 - qos.min_reliability) {
                    
                    constrained_graph.AddEdge(vertex.state, 
                                            edge.dst->state, 
                                            cost);
                }
            }
        }
        
        return constrained_graph;
    }
};
```

### 2. Social Network Analysis

```cpp
struct SocialUser {
    std::string user_id;
    std::string username;
    std::vector<std::string> interests;
    double influence_score;
    
    int64_t number;  // one for each user, given when it is loaded

    int64_t GetId() const {
        return number;  // not a hash of user_id: two strings can share a hash
    }
};

struct SocialConnection {
    double relationship_strength;  // 0.0 to 1.0
    ConnectionType type;           // FRIEND, FOLLOWER, COLLEAGUE, etc.
    double interaction_frequency;  // interactions per day
    
    bool operator<(const SocialConnection& other) const {
        // Stronger connections have lower "cost" for information propagation
        return relationship_strength > other.relationship_strength;
    }
    
    SocialConnection operator+(const SocialConnection& other) const {
        // Path strength is limited by weakest connection
        return {std::min(relationship_strength, other.relationship_strength),
               type,  // Keep first connection type
               std::min(interaction_frequency, other.interaction_frequency)};
    }
};

class SocialNetworkAnalyzer {
private:
    Graph<SocialUser, SocialConnection> social_graph_;
    
public:
    // Find influencers who can best reach a target audience
    std::vector<SocialUser> FindInfluencers(const std::vector<std::string>& target_interests,
                                          size_t max_influencers) {
        
        std::vector<SocialUser> influencers;
        std::set<std::string> covered_users;
        
        // Greedy algorithm to find influencers with maximum reach
        for (size_t i = 0; i < max_influencers; ++i) {
            SocialUser best_influencer = FindBestUncoveredInfluencer(target_interests, covered_users);
            
            if (best_influencer.user_id.empty()) break;  // No more suitable influencers
            
            influencers.push_back(best_influencer);
            
            // Add users reachable by this influencer to covered set
            auto reachable = FindReachableUsers(best_influencer, 3);  // 3 degrees of separation
            for (const auto& user : reachable) {
                covered_users.insert(user.user_id);
            }
        }
        
        return influencers;
    }
    
    // Find shortest path between users (degrees of separation)
    std::vector<SocialUser> FindConnectionPath(const SocialUser& from_user,
                                             const SocialUser& to_user) {
        
        SearchContext<SocialUser, SocialConnection> context;
        return BFS::Search(social_graph_, context, from_user, to_user);
    }
    
    // Identify communities using graph clustering
    std::vector<std::vector<SocialUser>> FindCommunities() {
        // Implement Louvain method for community detection
        return LouvainClustering();
    }
    
    // Predict information spread using epidemic models
    double PredictInformationSpread(const SocialUser& seed_user,
                                  const InformationType& info_type,
                                  double time_horizon_days) {
        
        // Use SIR (Susceptible-Infected-Recovered) model
        std::unordered_map<std::string, UserState> user_states;
        
        // Initialize all users as susceptible except seed
        for (const auto& vertex : social_graph_.vertices()) {
            SocialUser user = vertex.state;
            user_states[user.user_id] = (user.user_id == seed_user.user_id) ? UserState::INFECTED : UserState::SUSCEPTIBLE;
        }
        
        double infection_rate = GetInfectionRate(info_type);
        double recovery_rate = GetRecoveryRate(info_type);
        double time_step = 0.1;  // days
        
        // Counted in whole steps: a sum of 0.1 ten times is less than 1
        const long steps = std::lround(time_horizon_days / time_step);
        for (long step = 0; step < steps; ++step) {
            UpdateEpidemicModel(user_states, infection_rate, recovery_rate, time_step);
        }
        
        // Count total users who were infected
        size_t infected_count = 0;
        for (const auto& entry : user_states) {
            if (entry.second == UserState::INFECTED ||
                entry.second == UserState::RECOVERED) {
                infected_count++;
            }
        }
        
        if (user_states.empty()) return 0.0;
        return static_cast<double>(infected_count) / user_states.size();
    }
    
private:
    std::vector<SocialUser> FindReachableUsers(const SocialUser& source, int max_depth) {
        std::vector<SocialUser> reachable;
        std::unordered_set<std::string> visited;
        std::queue<std::pair<SocialUser, int>> queue;
        
        queue.push({source, 0});
        visited.insert(source.user_id);
        
        while (!queue.empty()) {
            SocialUser current_user = queue.front().first;
            int depth = queue.front().second;
            queue.pop();
            
            reachable.push_back(current_user);
            
            if (depth < max_depth) {
                auto* vertex = social_graph_.GetVertex(current_user);
                if (vertex == nullptr) continue;  // The source is not in the graph
                for (const auto& edge : vertex->edges_to) {
                    SocialUser neighbor = edge.dst->state;
                    
                    if (visited.find(neighbor.user_id) == visited.end()) {
                        visited.insert(neighbor.user_id);
                        queue.push({neighbor, depth + 1});
                    }
                }
            }
        }
        
        return reachable;
    }
};
```

This comprehensive collection of real-world examples demonstrates the versatility and power of libgraph across multiple domains, showing how the same core graph algorithms can be adapted to solve complex real-world problems through appropriate state modeling and cost functions.