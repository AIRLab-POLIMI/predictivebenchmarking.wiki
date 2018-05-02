# Docker setup

## Introduction
This wiki page aims to summarise the configuration settings to properly deploy a Docker instance of our framework, and most importantly of its data collection component, and the procedure to run the simulations within the configured Docker containers.

## The docker image
A docker image is essentially the equivalent of a VirtualBox virtual hard drive image. It contains all the binaries and the data that are necessary to run the desired virtualised application instance.  
In our case, the docker image is calles **rosimage:version2** and contains a full ros-core installation, plus all the additional modules and packages required by the slampbenchmarking tool. It also contains the slampbenchmarking directory, as cloned from the repository.  
Due to the lack of direct X11 support in Docker, simulations are executed in a console environment. Notably, this prevents RVIZ from being used for debug purposes. The provided Docker image already contains a modified launch.py script to execute the headless version fo the exploreambient.launch script contained in the launch directory; should it be necessary to update the Docker image with pulls from the repository, please remember to edit the launch.py script to point to the correct headless launch file.

## The docker execution environment
Exactly like VirtualBox is capable of executing several virtual machines out of the same virtual hard drive, Docker can launch several containers using the same image.  
Depending on the capabilities of the server being used for virtualization, it may be possible to launch multiple independent containers using the same rosimage:version2 image at the same time. The maximum amount of concurrent independent containers must be empirically determined for the used server; please note that launching too many containers will saturate CPU time and lead to incorrect simulations.  
It is important to note that changes performed to files within a container are only transient, i.e., they are not automatically saved back to the original image when the container is shut down. In order to save a modification to the content of a docker image, it is necessary to _commit_ the changes using the dedicated **docker commit** command (detailed below).  
In order to actually retrieve the datasets data and to store the results of an exploration, it is necessary to attach to each container an external physical path which resides in the server filesystem. This is conceptually identical to mounting a volume in a UNIX environment. To avoid conflicts between the containers, it is recommended to attach a different physical path to each container.    

## Manual execution
### Start a container
To launch a container, type in this sequence of commands (exemplified for container_1):
```
sudo -s (type password)
docker run -v /path/to/the/folder/with/the/datasets/and/outputs/folders/:/slampbenchmarking/runs/ -it rosimage:version2
```
At this point, you will be logged in as root into the container. To launch the exploration, type in the commands:
```
cd slampbenchmarking
source ./devel/setup.bash
cd python
python launch.py /slampbenchmarking/runs/datasets/
```
The datasets to be explored will be automatically read from, and the results of the exploration saved to, the appropriate filesystem path.    

### Terminate a container
To shut down a container, it is sufficient to type `exit` at the container shell prompt.

## Automatic execution
To simplify the deployment and the management of the containers, two reference scripts are provided.

### Setup named containers
The `setup_containers.sh` script contains an example of how named containers may be created as instances of the `rosimage:version2` Docker image.   
In order to setup the specified containers, it is sufficient to execute:
```
sh setup_containers.sh
```
from a bash shell with root privileges.   
The specified containers will be created one at a time. As the first container is created, its bash shell will be launched; to proceed with the creation of the remaining containers, simply type `exit`. Repeat the process until all containers have been created.   

### Start and stop a named container
Once the containers have been configured, it is possible to proceed to start and stop them by name.   
To start a container by name, type:
```
docker start container_name
```
in a bash shell with root privileges.   
Similarly, to stop a container by name, type:
```
docker stop container_name
```
It is also possible to terminate all running containers at once; to do so, simply type:
```
docker stop $(docker ps)
```

### Automatically start the explorations
The `start_containers.sh` script contains an example of how the created containers can be started in batch and automatically start performing explorations.   
Each container created from the `rosimage:version2` Docker image contains a `launch.sh` file in its root which contains the commands to start the automated explorations of the datasets contained in the `/slampbenchmarking/runs/datasets` folder of the container.   
To automatically start the configured containers, mount the necessary runs folders and launch the explorations, type:
```
sh start_containers.sh
```
in a bash shell with root privileges.   
Please note the script may require modifications, according to the number of containers that have to be executed and to the location of the associated runs folders in the server.   

## Miscellanea

### List all running containers
It may be useful to know which containers are running at any given moment.  
To do so, it is sufficient to execute the following command:
```
docker ps
```
The docker container name is written in the first column.

### Execute additional bash shells
In some cases, for instance in case of a crash of the simulation stack, it may be necessary to interact with a container using an additional shell.  
To launch an additional bash shell within an existing container, simply type the following command:  
```
docker exec -it container_number bash 
```
At this point, it is possible to see the processes running within the container with the usual `ps` command, and to terminate them with `killall`.

### Commit changes 
If some changes are made to the content of a container that have to be made permanent and survive the container's termination, they have to be committed to the docker image.  
To commit the changes of a given container to its docker image, use the following command:  
```
docker commit container_number rosimage:version2
```
Committed changes will be available to all containers that are started after the commit has taken place.  
Remember that any uncommitted change is transient and will be discarded at the container's termination.
