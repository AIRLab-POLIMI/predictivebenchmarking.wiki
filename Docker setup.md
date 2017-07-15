# Docker setup

## Introduction
This wiki page aims to summarise, in a concise but complete manner, the configuration settings of the Docker installation on the UniMi server and the procedure to run the simulations within the configured Docker containers.

## The docker image
A docker image is essentially the equivalent of a VirtualBox virtual hard drive image. It contains all the binaries and the data that are necessary to run the desired virtualised application instance.  
In our case, the docker image is calles **rosimage:version1** and contains a full ros-core installation, augmented with all the additional modules and packages required by the slampbenchmarking tool. It also contains the slampbenchmarking directory, as cloned from the repository.  
There are a couple of small differences compared to the slampbenchmarking project found on the repository, namely that there is now a revised exploreambient_headless.launch file that is launched by launch.py instead of exploreambient.launch. This launch file avoids launching RVIZ and also launches Stage in headless mode by means of the -g option. This is necessary because Docker, as it is, does not directly support graphical applications.

## The docker execution environment
Exactly like VirtualBox is capable of executing several virtual machines out of the same virtual hard drive, Docker can launch several containers using the same image.  
In our case, the physical resources of the server are sufficient to launch 4 independent containers using the same rosimage:version1 image. It is not recommended to launch more.  
It is important to note that changes performed to files within a container are only transient, i.e. they are not automatically saved back to the original image when the container is shut down. In order to save a modification to the content of a docker image, it is necessary to _commit_ the changes using the dedicated **docker commit** command (detailed below).  
In order to actually retrieve the datasets data and to store the results of an exploration, it is thus necessary to attach to each docker container an external physical path which resides in the server filesystem. This is conceptually identical to mounting a volume in a UNIX environment. To avoid conflicts between the containers, it is recommended to attach a different physical path to each container.  
There are already 4 physical paths set up for this purpose in **/media/aislab/DATA/slampbenchmarking/container_x**.  

## Starting up a container
To launch a container, type in this sequence of commands (exemplified for container_1):
```
sudo -s (type password)
docker run -v /media/aislab/DATA/slampbenchmarking/container_1/runs/:/slampbenchmarking/runs/ -it rosimage:version1
```
At this point, you will be logged in as root into the container. To launch the exploration, type in the usual commands:
```
cd slampbenchmarking
source ./devel/setup.bash
cd python
python launch.py /slampbenchmarking/runs/datasets/
```
The datasets to be explored will be automatically read from, and the results of the exploration saved to, the appropriate filesystem path.  
Please note that at this time they are not automatically uploaded to Dropbox, nor to any other remote location.  

## Terminate a container
To shut down a container, it is sufficient to type `exit` at the container shell prompt.

## See the running containers
It may be useful to know which containers are running at any given moment.  
To do so, it is sufficient to execute the following command:
```
docker ps
```
The docker container name is written in the first column.

## Execute additional bash shells
In some cases, for instance in case of a crash of the simulation stack, it may be necessary to interact with a container using an additional shell.  
To launch an additional bash shell within an existing container, simply type the following command:  
```
docker exec -it container_number bash 
```
At this point, it is possible to see the processes running within the container with the usual `ps` command, and to terminate them with `killall`.

## Commit changes 
If some changes are made to the content of a container that have to be made permanent and survive the container's termination, they have to be committed to the docker image.  
To commit the changes of a given container to its docker image, use the following command:  
```
docker commit container_number rosimage:version1
```
Committed changes will be available to all containers that are started after the commit has taken place.  
Remember that any uncommitted change is transient and will be discarded at the container's termination.