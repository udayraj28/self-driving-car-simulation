#include <iostream>
#include <vector>
#include <random>
#include <string>
#include <cmath>
#include <algorithm>
#include <iomanip>

// Forward declarations
class Object;
class State;
class Environment;
class DecisionMaker;
class Simulator;


// OBJECT CLASS - Represents obstacles in the environment

class Object {
private:
    double distance_;  // Distance along the road (y-axis)
    int lane_;         // Lane of the object (0, 1, or 2)

public:
    Object(double distance = 0.0, int lane = 1) : distance_(distance), lane_(lane) {}
    
    double getDistance() const { return distance_; }
    int getLane() const { return lane_; }
    void setDistance(double distance) { distance_ = distance; }
    void setLane(int lane) { lane_ = lane; }
};


// STATE CLASS - Represents the car's current state

class State {
private:
    double speed_;                    // Current speed of the car (0-100 km/h)
    std::vector<Object> objects_;     // Objects in the environment
    int current_lane_;               // Current lane (0, 1, or 2)
    double position_x_;              // X position (lane position)
    double position_y_;              // Y position (distance along road)
    bool collision_;                 // Whether collision occurred

public:
    State(double speed = 30.0, const std::vector<Object>& objects = {}, int lane = 1, 
          double x = 0.0, double y = 0.0, bool collision = false) 
        : speed_(speed), objects_(objects), current_lane_(lane), 
          position_x_(x), position_y_(y), collision_(collision) {}
    
    // Getters
    double getSpeed() const { return speed_; }
    const std::vector<Object>& getObjects() const { return objects_; }
    int getCurrentLane() const { return current_lane_; }
    double getPositionX() const { return position_x_; }
    double getPositionY() const { return position_y_; }
    bool hasCollision() const { return collision_; }
    
    // Setters
    void setSpeed(double speed) { speed_ = speed; }
    void setObjects(const std::vector<Object>& objects) { objects_ = objects; }
    void setCurrentLane(int lane) { current_lane_ = lane; position_x_ = lane; }
    void setPositionY(double y) { position_y_ = y; }
    void setCollision(bool collision) { collision_ = collision; }
    
    // State evaluation methods
    double getNearestObjectDistance() const {
        double minDist = 50.0; // Default if no objects in same lane
        bool found = false;
        
        for (const auto& obj : objects_) {
            if (obj.getLane() == current_lane_ && obj.getDistance() > position_y_) {
                double dist = obj.getDistance() - position_y_;
                if (dist < minDist) {
                    minDist = dist;
                    found = true;
                }
            }
        }
        
        return found ? minDist : 50.0;
    }
    
    bool isDangerous() const {
        return getNearestObjectDistance() < 10.0 && hasObjectInCurrentLane();
    }
    
    bool isThreatening() const {
        return getNearestObjectDistance() < 25.0 && hasObjectInCurrentLane();
    }
    
    bool hasObjectInCurrentLane() const {
        for (const auto& obj : objects_) {
            if (obj.getLane() == current_lane_ && obj.getDistance() > position_y_) {
                return true;
            }
        }
        return false;
    }
};


// ACTION ENUM - Possible actions the car can take

enum class Action {
    ACCELERATE,
    BRAKE,
    MAINTAIN_SPEED,
    CHANGE_LANE_LEFT,
    CHANGE_LANE_RIGHT,
    MAINTAIN_LANE
};


// ENVIRONMENT CLASS - Manages the simulation environment

class Environment {
private:
    std::mt19937 rng_;
    std::uniform_real_distribution<double> noise_dist_;
    std::uniform_real_distribution<double> object_dist_;

public:
    Environment() : rng_(std::random_device{}()), 
                   noise_dist_(-2.0, 2.0), 
                   object_dist_(15.0, 45.0) {}
    
    std::vector<Object> generateObjects(int current_lane, double distance_traveled) {
        std::vector<Object> objects;
        
        // Random number of objects (0-3)
        int num_objects = std::uniform_int_distribution<int>(0, 3)(rng_);
        
        for (int i = 0; i < num_objects; ++i) {
            double dist = object_dist_(rng_);
            
            // Higher probability of placing in current lane early in simulation
            double currentLaneProbability = distance_traveled < 100.0 ? 0.6 : 0.3;
            int lane;
            
            if (std::uniform_real_distribution<double>(0.0, 1.0)(rng_) < currentLaneProbability) {
                lane = current_lane;
            } else {
                lane = std::uniform_int_distribution<int>(0, 2)(rng_);
                if (lane == current_lane && num_objects > 1) {
                    lane = (lane + 1) % 3;
                }
            }
            
            objects.emplace_back(dist + distance_traveled, lane);
        }
        
        // Sort objects by distance
        std::sort(objects.begin(), objects.end(), 
                  [](const Object& a, const Object& b) { 
                      return a.getDistance() < b.getDistance(); 
                  });
        
        return objects;
    }
    
    double getNoise() { return noise_dist_(rng_); }
};


// DECISION MAKER CLASS - Implements the state space search logic

class DecisionMaker {
private:
    int last_lane_change_step_;
    int lane_change_cooldown_;
    static const int DEFAULT_COOLDOWN = 10;

public:
    DecisionMaker() : last_lane_change_step_(-DEFAULT_COOLDOWN), 
                      lane_change_cooldown_(DEFAULT_COOLDOWN) {}
    
    Action decideNextAction(const State& state, int current_step) {
        if (state.isDangerous()) {
            // Immediate danger - prioritize safety
            bool can_change_lane = (current_step - last_lane_change_step_) >= lane_change_cooldown_;
            
            if (can_change_lane && state.getCurrentLane() > 0 && isLaneClear(state, state.getCurrentLane() - 1, 15.0)) {
                return Action::CHANGE_LANE_LEFT;
            } else if (can_change_lane && state.getCurrentLane() < 2 && isLaneClear(state, state.getCurrentLane() + 1, 15.0)) {
                return Action::CHANGE_LANE_RIGHT;
            } else {
                return Action::BRAKE;
            }
        } else if (state.isThreatening()) {
            return Action::BRAKE;
        } else {
            // Safe conditions
            if (state.getSpeed() < 40.0) {
                return Action::ACCELERATE;
            } else {
                return Action::MAINTAIN_SPEED;
            }
        }
    }
    
    bool isLaneClear(const State& state, int lane, double range) {
        for (const auto& obj : state.getObjects()) {
            if (obj.getLane() == lane && 
                obj.getDistance() > state.getPositionY() && 
                obj.getDistance() < state.getPositionY() + range) {
                return false;
            }
        }
        return true;
    }
    
    void recordLaneChange(int step) {
        last_lane_change_step_ = step;
    }
    
    std::string actionToString(Action action) const {
        switch (action) {
            case Action::ACCELERATE: return "Accelerate";
            case Action::BRAKE: return "Brake";
            case Action::MAINTAIN_SPEED: return "Maintain Speed";
            case Action::CHANGE_LANE_LEFT: return "Change Lane Left";
            case Action::CHANGE_LANE_RIGHT: return "Change Lane Right";
            case Action::MAINTAIN_LANE: return "Maintain Lane";
            default: return "Unknown";
        }
    }
};


// SIMULATOR CLASS - Main simulation controller

class Simulator {
private:
    State current_state_;
    Environment environment_;
    DecisionMaker decision_maker_;
    double checkpoint_distance_;
    double distance_traveled_;
    int step_counter_;

public:
    Simulator() : current_state_(30.0, {}, 1, 1.0, 0.0, false),
                  checkpoint_distance_(200.0),
                  distance_traveled_(0.0),
                  step_counter_(0) {}
    
    void run() {
        std::cout << "Self-Driving Car Simulation - State Space Search Demo" << std::endl;
        std::cout << "===================================================" << std::endl;
        std::cout << "Goal: Reach the checkpoint (200m) safely by avoiding obstacles" << std::endl;
        std::cout << "States: Speed, Nearby Objects, Current Lane" << std::endl;
        std::cout << "Actions: Accelerate, Brake, Change Lane, Maintain Lane" << std::endl;
        std::cout << "---------------------------------------------------" << std::endl;

        int step_count = 0;
        const int max_steps = 1000;

        while (step_count < max_steps) {
            printState();
            
            Action next_action = decision_maker_.decideNextAction(current_state_, step_count);
            std::cout << "Decided Action: " << decision_maker_.actionToString(next_action) << std::endl;
            
            bool reached_checkpoint = step();
            step_count++;
            
            if (reached_checkpoint) {
                std::cout << "\nSUCCESS: Reached checkpoint safely after " << step_count << " steps!" << std::endl;
                break;
            }
            
            if (current_state_.hasCollision()) {
                std::cout << "\nFAILURE: Collision occurred after " << step_count << " steps!" << std::endl;
                break;
            }
        }
        
        if (step_count >= max_steps) {
            std::cout << "\nSimulation ended after maximum steps without reaching checkpoint." << std::endl;
        }
    }

private:
    bool step() {
        step_counter_++;
        
        // Generate new objects periodically
        if (static_cast<int>(distance_traveled_) % 50 == 0) {
            auto objects = environment_.generateObjects(current_state_.getCurrentLane(), distance_traveled_);
            current_state_.setObjects(objects);
        }
        
        // Decide on next action
        Action action = decision_maker_.decideNextAction(current_state_, step_counter_);
        
        // Apply the action
        applyAction(action);
        
        // Check if reached checkpoint
        return current_state_.getPositionY() >= checkpoint_distance_;
    }
    
    void applyAction(Action action) {
        State new_state = current_state_;
        
        // Apply the action
        switch (action) {
            case Action::ACCELERATE:
                new_state.setSpeed(std::min(60.0, new_state.getSpeed() + 5.0 + environment_.getNoise()));
                break;
            case Action::BRAKE:
                new_state.setSpeed(std::max(5.0, new_state.getSpeed() - 10.0 - abs(environment_.getNoise())));
                break;
            case Action::MAINTAIN_SPEED:
                new_state.setSpeed(new_state.getSpeed() + environment_.getNoise());
                new_state.setSpeed(std::max(0.0, std::min(60.0, new_state.getSpeed())));
                break;
            case Action::CHANGE_LANE_LEFT:
                if (new_state.getCurrentLane() > 0) {
                    new_state.setCurrentLane(new_state.getCurrentLane() - 1);
                    decision_maker_.recordLaneChange(step_counter_);
                }
                break;
            case Action::CHANGE_LANE_RIGHT:
                if (new_state.getCurrentLane() < 2) {
                    new_state.setCurrentLane(new_state.getCurrentLane() + 1);
                    decision_maker_.recordLaneChange(step_counter_);
                }
                break;
            case Action::MAINTAIN_LANE:
                // Do nothing
                break;
        }
        
        // Move forward based on speed
        double dt = 0.1;
        new_state.setPositionY(new_state.getPositionY() + (new_state.getSpeed() / 10.0) * dt);
        distance_traveled_ = new_state.getPositionY();
        
        // Check for collisions
        for (const auto& obj : new_state.getObjects()) {
            if (obj.getLane() == new_state.getCurrentLane() && 
                obj.getDistance() > new_state.getPositionY()) {
                if ((obj.getDistance() - new_state.getPositionY()) < 3.0) {
                    new_state.setCollision(true);
                }
            }
        }
        
        current_state_ = new_state;
    }
    
    void printState() const {
        std::cout << std::fixed << std::setprecision(2);
        std::cout << "\n--- Current State ---" << std::endl;
        std::cout << "Speed: " << current_state_.getSpeed() << " km/h" << std::endl;
        std::cout << "Lane: " << current_state_.getCurrentLane() 
                  << " (X pos: " << current_state_.getPositionX() << ")" << std::endl;
        std::cout << "Position: Y=" << current_state_.getPositionY() << " m" << std::endl;
        std::cout << "Distance to checkpoint: " << (checkpoint_distance_ - distance_traveled_) << " m" << std::endl;
        std::cout << "Nearest object: " << current_state_.getNearestObjectDistance() << " m ahead" << std::endl;
        
        std::cout << "Objects ahead: ";
        int objects_shown = 0;
        for (const auto& obj : current_state_.getObjects()) {
            if (obj.getDistance() > current_state_.getPositionY() && objects_shown < 3) {
                std::cout << std::fixed << std::setprecision(1) 
                          << (obj.getDistance() - current_state_.getPositionY()) 
                          << "m(L" << obj.getLane() << ") ";
                if (obj.getLane() == current_state_.getCurrentLane()) {
                    std::cout << "[PLANT] ";
                } else {
                    std::cout << "[PLANT-OTHER-LANE] ";
                }
                objects_shown++;
            }
        }
        if (objects_shown == 0) std::cout << "None in front";
        std::cout << std::endl;
        
        std::cout << "Collision: " << (current_state_.hasCollision() ? "YES" : "NO") << std::endl;
    }
};


// MAIN FUNCTION

int main() {
    Simulator simulator;
    simulator.run();
    return 0;
}