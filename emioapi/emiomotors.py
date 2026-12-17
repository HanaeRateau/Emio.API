from dataclasses import field
from math import pi
from threading import Lock

from dynamixelmotorsapi import DynamixelMotors

from emioapi._logging_config import emiologger


class EmioMotors(DynamixelMotors):
    """
    Class to control Emio motors.
    The class is designed to be used with the Emio device.
    The motors are controlled in position mode. The class is thread-safe and can be used in a multi-threaded environment.

    **Important**: the security temperature for the motors is 53°C. Above this temperature, the motors turn the torque off. Close the connection and turn off Emio, let it cool for a few minutes then Emio back on.

    It is a wrapper around the `DynamixelMotors` class from the `dynamixelmotorsapi` package, with some specific configurations for the Emio device.
    You can find the documentation of the DynamixelMotors class in the [dynamixelmotorsapi](./dynamixelmotors-api.md) package.

    Example:
        ```python
        from emioapi import EmioMotors

        # Create an instance of EmioMotors
        motors = EmioMotors()

        # Open connection to the motors (optionally specify device name)
        if motors.open():
            # Print current angles in radians
            print("Current angles (rad):", motors.angles)

            # Set new goal angles (example values)
            motors.angles = [0.5, 1.0, -0.5, 1.0]

            # Print status
            motors.printStatus()

            # Close connection when done
            motors.close()
        else:
            print("Failed to connect to motors.")
        ```

    """

    #####################
    ###### METHODS ######
    #####################

    def __init__(self):
        super().__init__(
            [
                {
                    "id": [0, 1, 2, 3],
                    "model": "XM430-W210",
                    "pulley_radius": 20,
                    "pulse_center": 2048,
                    "max_vel": 1000,
                    "baud_rate": 1000000,
                }
            ]
        )

    def open(self, device_name: str = None, multi_turn: bool = False) -> bool:
        super_res = super().open(device_name, multi_turn)

        # If the security temperature of the motors is not set, set it to 53 degress Celsius
        if self.temp_limits != [53] * 4:
            self.torque = False
            self.temp_limits = [53] * 4
            self.torque = True
        return super_res
