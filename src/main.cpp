#include "main.h"

#include "lemlib/api.hpp" // IWYU pragma: keep
#include "pros/abstract_motor.hpp"
#include "pros/adi.hpp"
#include "pros/imu.hpp"	  // IWYU pragma: keep
#include "pros/misc.h"	  // IWYU pragma: keep
#include "pros/motors.h"  // IWYU pragma: keep
#include <cstddef>        // IWYU pragma: keep



double trackWidth = 12.5;

pros::Controller ctrl(pros::E_CONTROLLER_MASTER);

pros::Imu imu(11);
pros::MotorGroup leftDrive({-15, -4}, pros::MotorGears::blue);
pros::Motor leftHalf(5, pros::MotorGears::green);
pros::MotorGroup rightDrive({16, 6}, pros::MotorGears::blue);
pros::Motor rightHalf(-7, pros::MotorGears::green);


pros::Motor toggle(-10, pros::MotorGears::green);

pros::MotorGroup cascade({20, -19}, pros::MotorGears::red);


pros::IMU inertial(20);


lemlib::Drivetrain drivetrain(&leftDrive, &rightDrive, trackWidth, lemlib::Omniwheel::NEW_275, 360, 2);

pros::Optical colour(1);

pros::adi::Pneumatics claw('A', false);

lemlib::OdomSensors sensors(nullptr, 
                            nullptr, 
                            nullptr, 
                            nullptr, 
                            &inertial 
);



/* ---------------------------------------------------------------------------------------------------------------------------------*/
// lateral PID controller
lemlib::ControllerSettings lateral_controller(10, // proportional gain (kP)
                                              0, // integral gain (kI)
                                              3, // derivative gain (kD)
                                              0, // anti windup
                                              0, // small error range, in inches
                                              0, // small error range timeout, in milliseconds
                                              0, // large error range, in inches
                                              0, // large error range timeout, in milliseconds
                                              0 // maximum acceleration (slew)
);

// angular PID controller
lemlib::ControllerSettings angular_controller(8, // proportional gain (kP)
                                              0, // integral gain (kI)
                                              13, // derivative gain (kD)
                                              0, // anti windup
                                              0, // small error range, in inches
                                              0, // small error range timeout, in milliseconds
                                              0, // large error range, in inches
                                              0, // large error range timeout, in milliseconds
                                              0 // maximum acceleration (slew)
);



/* ---------------------------------------------------------------------------------------------------------------------------------*/



lemlib::ExpoDriveCurve throttleCurve(3, 
                                     10, 
                                     1.019 
);

lemlib::ExpoDriveCurve steerCurve(3, 
                                  10, 
                                  1.019 
);

lemlib::Chassis chassis(drivetrain,
                        lateral_controller,
                        angular_controller,
                        sensors,
                        &throttleCurve, 
                        &steerCurve
);

bool autoToggle = true;

void initialize() 
{
	
    chassis.calibrate();
    pros::lcd::initialize(); 


     pros::Task screen_task([&]() {
        while (true) { 
          //  pros::lcd::print(1, "Rotation Sensor: %i", rotation_sensor.get_position());
		    pros::lcd::print(2, "X: %f", chassis.getPose().x);
            pros::lcd::print(3, "Y: %f", chassis.getPose().y);
            pros::lcd::print(4, "Theta: %f", chassis.getPose().theta);
    

        pros::delay(40); 
        } 
     });




    pros::delay(100);
}



void autonomous() 
{

    chassis.setPose(0, 0, 0);
    chassis.moveToPoint(5, 0, 5000);
}   



void opcontrol() {

        pros::Controller controller(pros::E_CONTROLLER_MASTER);

        while (true) 
		{
            

            int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
            int rightX = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_X);


            // leftDrive.arcade(leftY, rightX);
            // rightDrive.arcade(leftY, rightX);
            // leftHalf.arcade(leftY, rightX);
            // rightHalf.arcade(leftY, rightX);

            int leftPower = leftY + rightX;
            int rightPower = leftY - rightX;

            leftDrive.move(leftPower);
            rightDrive.move(rightPower);
            leftHalf.move(leftPower);
            rightHalf.move(rightPower);

            //cascade control 
            if (ctrl.get_digital(pros::E_CONTROLLER_DIGITAL_X)) {
                cascade.move(127);
            } else if (ctrl.get_digital(pros::E_CONTROLLER_DIGITAL_B)) {
                cascade.move(-127);
            } else {
                cascade.brake();
                cascade.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
            }

            //toggle
            if (ctrl.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
                toggle.move(56);
            } else if (ctrl.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
                toggle.move(-56);
            } else {
                toggle.move(0);
            }
            
            // claw
            if (ctrl.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
                claw.toggle();
            }
            
            if (ctrl.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_LEFT)) {
                autoToggle = !autoToggle;
            }
            

            // auto toggle
            double hue = colour.get_hue();
            int prox = colour.get_proximity();
            
            if (prox > 200) {
                colour.set_led_pwm(75);
            } else {
                colour.set_led_pwm(0);
            }
            if (prox > 200 && autoToggle) {     
                // RED TEAM
                if (hue > 25 && hue < 50){
                // BLUE TEAM
                //if (hue > 300 && hue < 360) {
                    toggle.move(0);
                    //pros::lcd::print(1, "NOT Rotating");
                }
                else {
                    toggle.move(-72);
                    //pros::lcd::print(1, "Rotating");
                }
            } else {
                //pros::lcd::print(0, "no ojbect close");
            }


            pros::delay(25);

                
        }
}