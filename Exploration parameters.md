# Exploration parameters

## Introduction
This wiki page briefly explains the simulated explorations parameters of the framework.

## Stage
The Stage robot simulator provides a virtual world populated by mobile robots and sensors, along with various objects for the robots to sense and manipulate. For our purposes, Stage is used to simulate single robot explorations of the different environments that collectively form the training dataset. Three files are absolutely mandatory for Stage to work correctly: p3at.inc, hokuyo.inc, floorplan.inc. These files must always reside in the runs/datasets folder of the project's main folder.  

### P3AT.inc
This file contains the definition of the basic properties of the virtual differential robot that Stage simulates. It is based around the Pioneer 3-AT robotic platform.  
There are a few important parameters that must be configured for Stage to effectively simulate a differential robot:  

* Localization can be set either to **odom** or to **gps**. Set it to **gps** to provide ROS with impossibly accurate pose readings. For normal operation, this property must be set to **odom** in order to properly simulate the presence of noise in the odometry readings.  
* The odometry error is configured via the **odom_error** property. In the latest implementation of the Stage simulator, it is defined as an array of four components: [x y z theta] in this order. Each component represents the amount of error that is introduced in the integration process on top of the actual position. For instance, a 0.01 value over x implies that for every meter travelled by the robot, the odometry estimate of the robot pose will be off by 1 centimeter (i.e. the robot thinks it's travelled 1.01 meters). Please note that the theta parameter is degrees.    
* The velocity bounds, acceleration bounds, robot size and laser position should be set to realistically simulate a non-holonomic, differential robot and to allow full explorations of environments even through narrow doors. Please note that the laser height must be set to either zero or a negative number for Stage to properly simulate object detection. 

### Hokuyo.inc
This file contains the definition of the basic properties of the virtual laser / range finder that the virtual robot is equipped with.  
We hereby list the main properties that should be set for proper operation:  

* The **range** property defines the boundaries within which the laser is able to perceive objects. It is defined as a two-element array: [min_distance max_distance], with distance expressed in meters.  
* The **fov** property defines the field of view of the laser, i.e. the overall symmetrical angle within which the laser is able to perceive objects. Please note that also this property is measured in degrees, not radians.  
* The **samples** property defines the granularity of the perceptions taken by the laser within its field of view. For instance, a value of 180 with a fov of 180 degrees implies a sensibility of 1 degree.
