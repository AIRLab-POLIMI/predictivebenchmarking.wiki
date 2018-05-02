# Configuration

## Introduction
This wiki page briefly explains the meaning and effect of all parameters of the Robotic Performance Prediction Framework (RPPF).

## Stage
The Stage robot simulator provides a virtual world populated by mobile robots and sensors, along with various objects for the robots to sense and manipulate. In the context of the RPPF, Stage is used to simulate single robot explorations of the different environments that collectively form the training dataset. Three files are absolutely mandatory for Stage to work correctly: p3at.inc, hokuyo.inc, floorplan.inc. These files must always reside in the runs/datasets folder of the RPPF.  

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

## Compilation process and dependencies 
The RPPF tool suite is meant to be as self-contained as possible, but there are a few important steps that must be manually executed to use it.

* A full installation of ROS must be performed. The RPPF is built around, and tested with, the **kinetic** ROS distribution. Do not use it with earlier versions of ROS. Pay extra care when using with future versions of ROS, as compatibility issues may arise for certain packages.  
* The following packages are absolutely mandatory for the RPPF to work and must be installed manually according to the package manager used on the host operating system: ros-kinetic-stage ros-kinetic-stage-ros ros-kinetic-opengm ros-kinetic-opencv3 ros-kinetic-libdlib [insert others, don't remember them all ATM].  
* Depending on the ROS repository you use, ros-kinetic-libdlib may or may not be available for installation via APT on Ubuntu. If not, use the deb file included in the src directory for the x86_64 architecture.  
* There is a known issue with the printf.h header included in Ubuntu that prevents the compilation of the explorer package in release mode. The issue stems from the usage of **__wur __THROW** in place of **__THROW __wur**. A patched version of this header file and of the explorer package is included within the src folder of the RPPF. This version of the explorer package should automatically use the local patched version of the printf.h header file; if not, directly install it on the system (the fix has no known side effects).  
* Before attempting compilation, run the config.sh script in the RPPF project root directory. This script will configure the catkin compilation environment to optimize the code for Release and set the necessary hooks and dependencies for the ipa_room_segmentation package, which includes the Voronoi graph extractor tool, to compile correctly. Failure to do so may prevent the package from compiling or produce code that is up to 10x slower than its optimized counterpart.  
* WARNING: as several packages included in the src directory are also available on the public ros-kinetic repository, one may be tempted to remove them from the src directory and simply install the most up to date version via APT. **DON'T DO IT**. These packages have been forked for a reason, namely that there are several bugs affecting their publicly available versions that have been lingering for years without any fix. On top of that, several tweaks have been added to improve crash prevention and foster recoverability that have not been committed to the public repository. Finally, these versions have been frozen in time to work with ROS kinetic without compatibility issues; further updates may break this compatibility. There will come a day when everything will be pushed back to the public repositories so that no other programmer has to suffer, but that day hasn't come yet.  
