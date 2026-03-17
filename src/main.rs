use vexide::{controller, prelude::*};

const DEADZONE: f64 = 0.01;

fn clamp<T: std::cmp::PartialOrd + Copy>(a: T, lower: T, upper: T) -> T {
    if a > upper {
        upper
    } else if a < lower {
        lower
    } else {
        a
    }
}

pub struct Drivetrain {
    left_motors: [Motor; 3],
    right_motors: [Motor; 3],
    imu: InertialSensor,
}

struct Robot {
    drivetrain: Drivetrain,
    controller: Controller,
}

impl Compete for Robot {
    async fn disabled(&mut self) {
        println!("Disabled!")
    }

    async fn autonomous(&mut self) {
        println!("Autonomous!");
    }

    async fn driver(&mut self) {
        println!("Driver!");
        loop {
            let state = self.controller.state().unwrap_or_default();


            let stick_y = if state.left_stick.y().abs() > DEADZONE {state.left_stick.y()} else {0.0};
            let stick_x = if state.right_stick.x().abs() > DEADZONE {state.right_stick.x()} else {0.0};

            let left_control = clamp(stick_y + stick_x, -1.0, 1.0);
            let right_control = clamp(stick_y - stick_x, -1.0, 1.0);

            for motor in self.drivetrain.left_motors.iter_mut() {
                let _ = motor.set_voltage(left_control * motor.max_voltage());
            }

            for motor in self.drivetrain.right_motors.iter_mut() {
                let _ = motor.set_voltage(right_control * motor.max_voltage());
            }

            sleep(Controller::UPDATE_INTERVAL).await;
        }
    }
}


#[vexide::main]
async fn main(peripherals: Peripherals) {
    let mut robot = Robot {
        controller: peripherals.primary_controller,

        drivetrain: Drivetrain { 
            left_motors: [
                Motor::new(peripherals.port_1, Gearset::Blue, Direction::Reverse),
                Motor::new(peripherals.port_2, Gearset::Blue, Direction::Reverse),
                Motor::new(peripherals.port_3, Gearset::Blue, Direction::Reverse),
            ], 
            right_motors: [
                Motor::new(peripherals.port_4, Gearset::Blue, Direction::Forward),
                Motor::new(peripherals.port_5, Gearset::Blue, Direction::Forward),
                Motor::new(peripherals.port_6, Gearset::Blue, Direction::Forward),

            ], 
            imu: InertialSensor::new(peripherals.port_8),
        },
    };

    _ = robot.drivetrain.imu.calibrate().await;

    robot.compete().await;
}
