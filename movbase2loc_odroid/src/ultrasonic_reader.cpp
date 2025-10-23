#include <wiringPi.h>
#include <rclcpp/rclcpp.hpp>
#include "movbase2loc_msgs/msg/ultrasonic.hpp"

// Pin definitions (wPi numbers from gpio readall)
#define PIN_TRIGGER 11                     ///< Pin del trigger
#define PIN_ECHO_BACK 23                   ///< Pin del ultrasonido trasero
#define PIN_ECHO_LEFT 21                   ///< Pin del ultrasonido izquierdo
#define PIN_ECHO_RIGHT 4                   ///< Pin del ultrasonido derecho
#define PIN_OUTPUT_ENABLE 6                ///< Pin de habilitación del buffer

class UltrasonicReader : public rclcpp::Node {
public:
    UltrasonicReader() : Node("ultrasonic_reader") {
        // Create publisher
        publisher_ = this->create_publisher<movbase2loc_msgs::msg::Ultrasonic>(
            "/sensors/ultrasonics", 10);
        
        // Setup GPIO pins
        setupGPIO();
        
        // Create timer for periodic measurements
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(100),  // 10 Hz
            std::bind(&UltrasonicReader::timerCallback, this));
            
        RCLCPP_INFO(this->get_logger(), "Ultrasonic reader started (polling mode)");
    }

private:
    void setupGPIO() {
        RCLCPP_INFO(this->get_logger(), "Setting up GPIO pins...");
        
        // Configure pins
        pinMode(PIN_TRIGGER, OUTPUT);
        pinMode(PIN_ECHO_BACK, INPUT);
        pinMode(PIN_ECHO_LEFT, INPUT);
        pinMode(PIN_ECHO_RIGHT, INPUT);
        pinMode(PIN_OUTPUT_ENABLE, OUTPUT);
        
        // Initialize states
        digitalWrite(PIN_TRIGGER, LOW);
        digitalWrite(PIN_OUTPUT_ENABLE, HIGH);  // Enable buffer
        
        // Let sensors stabilize
        delay(500);
        
        RCLCPP_INFO(this->get_logger(), "GPIO setup complete");
    }
    
    void timerCallback() {
        auto msg = movbase2loc_msgs::msg::Ultrasonic();
        
        // Measure each sensor
        double back_cm = measureDistance(PIN_ECHO_BACK);
        delay(5);  // Small delay between sensors to avoid interference
        
        double left_cm = measureDistance(PIN_ECHO_LEFT);
        delay(5);
        
        double right_cm = measureDistance(PIN_ECHO_RIGHT);
        
        // Convert to meters and assign to message
        msg.back = (back_cm > 0) ? back_cm / 100.0 : 0.0;
        msg.left = (left_cm > 0) ? left_cm / 100.0 : 1.0; //FIXME: for now the sensor doesnt work
        msg.right = (right_cm > 0) ? right_cm / 100.0 : 0.0;
        
        // Publish
        publisher_->publish(msg);
        
        // Log periodically (every 10 messages to avoid spam)
        if (++log_counter_ % 10 == 0) {
            RCLCPP_DEBUG(this->get_logger(), 
                "Distances [m] - Back: %.2f, Left: %.2f, Right: %.2f",
                msg.back, msg.left, msg.right);
                
            if (msg.back == 0.0 || msg.left == 0.0 || msg.right == 0.0) {
                RCLCPP_WARN(this->get_logger(), 
                    "Some sensors returning 0 - check connections");
            }
        }
    }
    
    double measureDistance(int echoPin) {
        // Send trigger pulse
        digitalWrite(PIN_TRIGGER, LOW);
        delayMicroseconds(2);
        digitalWrite(PIN_TRIGGER, HIGH);
        delayMicroseconds(10);
        digitalWrite(PIN_TRIGGER, LOW);
        
        // Wait for echo start
        int timeout = 30000;  // 30ms
        int countdown = timeout;
        while (digitalRead(echoPin) == LOW && countdown > 0) {
            countdown--;
            delayMicroseconds(1);
        }
        
        if (countdown <= 0) {
            return -1.0;  // No echo received
        }
        
        // Measure echo duration
        unsigned long startTime = micros();
        countdown = timeout;
        while (digitalRead(echoPin) == HIGH && countdown > 0) {
            countdown--;
            delayMicroseconds(1);
        }
        unsigned long endTime = micros();
        
        if (countdown <= 0) {
            return -1.0;  // Echo too long
        }
        
        // Calculate distance
        unsigned long duration = endTime - startTime;
        double distance_cm = (duration * 0.0343) / 2.0;
        
        // Validate range (2cm to 400cm for typical ultrasonic sensors)
        if (distance_cm < 2.0 || distance_cm > 400.0) {
            return -1.0;
        }
        
        return distance_cm;
    }
    
    rclcpp::Publisher<movbase2loc_msgs::msg::Ultrasonic>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
    int log_counter_ = 0;
};

int main(int argc, char** argv) {
    // Initialize WiringPi BEFORE ROS2
    if (wiringPiSetup() == -1) {
        std::cerr << "Failed to initialize WiringPi!" << std::endl;
        std::cerr << "Make sure you're running with sudo or have GPIO permissions" << std::endl;
        return EXIT_FAILURE;
    }
    
    // Initialize ROS2
    rclcpp::init(argc, argv);
    
    try {
        // Create and spin node
        auto node = std::make_shared<UltrasonicReader>();
        rclcpp::spin(node);
    } catch (const std::exception& e) {
        std::cerr << "Exception: " << e.what() << std::endl;
    }
    
    rclcpp::shutdown();
    return EXIT_SUCCESS;
}
