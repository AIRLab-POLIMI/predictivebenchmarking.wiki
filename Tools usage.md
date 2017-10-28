# Tools usage

## Introduction
This wiki page describes the syntax and proper usage of each of the tools that form the Robotic Performance Prediction Framework (RPPF). The tools list is organized in sections according to the directory each tool belongs to; within each section, the tools are listed in alphabetical order. 

## python

### addMITScale.py
Syntax: ```python addMITScale.py <xml_input_path> <xml_output_path>```  
Usage: this tool adds to each MIT dataset XML file stored in ```<xml_input_path>``` the missing scale parameter (which for MIT is 1 pixel = 1 meter) and stores the modified XML files in ```<xml_output_path>```.

### adjust_metric.py
Syntax: ```python adjust_metric.py <runs_outputs_folder>```  
Usage: this tool filters, from each run, the redundant poses that occur whenever the robot stops in a position - either to "think" or because the exploration has ended. 

### adjust_output.py
Syntax: ```python adjust_metric.py <runs_outputs_folder>```  
Usage: this tool removes the last line of the SLAM output log file from each run in ```<runs_outputs_folder>```, in order to avoid parsing errors due to untimely termination of the exploration process.

### avg.py
Syntax: ```python avg.py <errors.csv>```  
Usage: this tool aggregates the performance data of the individual runs for each of the datasets contained in the ```<errors.csv>``` (see writecsv.py below) and writes a corresponding ```<avg.csv>``` file.

### compare_images.py
Usage: this module is part of the RPPF autonomous exploration system and is not meant to be invoked manually. It performs a bitmap comparison between two snapshots of the same virtual environment at different time points and computes a metric that describes how much the two are different.

### generateAll.py
Syntax: ```python generateAll.py <folder_of_individual_output_run> [True|False]>```  
Usage: given the directory of an individual output run, this tool generates all the support files that are necessary for the RPPF to actually train the models and perform predictions. More specifically:  

* If the second (optional) parameter is set to True, it converts the .bag ground truth trajectory data into a .log ground truth trajectory data. Otherwise, the .log file is assumed to be already present and the conversion is skipped;  
* It creates a Relations folder and generates both the ordered and randomly sampled relations files;  
* It invokes the Freiburg Metric Evaluator tool on the generated relations, storing the corresponding error files in an Error folder;  
* It plots a trajectories.png file overlaying the ground truth trajectory (in green) with the estimated SLAM trajectory (in red);  
* It uses the last available map snapshot and the freshly computed mean translation error from the randomly sampled relations to generate an overlayed errorMap.png file.  

Under normal conditions, there is no need to manually execute this component, as it is automatically invoked by launch.py at the end of each exploration run. However, it can also be executed manually, for instance to compute the relations associated with existing real world datasets (e.g. the RAWSEEDS Bicocca indoor datasets).

### launch.py
Syntax: ```python launch.py <runs_datasets_folder>```  
Usage: given a directory containing the .world and .png files of the datasets to explore and the necessary .inc files for Stage, it launches an automatic exploration process that performs multiple autonomous explorations for each dataset. By modifying the internal parameters of this file it is possible to set the number of runs to perform for each dataset (num_runs), the amount of time to wait between snapshots (seconds_mapsave), the overall maximum number of snapshots (maxmapsave) and the threshold for the image comparison algorithm below which the exploration process is halted.

### plot_GT.py
Syntax: ```python plot_GT.py <xml_input_path> <output_path> [True|False] [True|False]```  
Usage: plots the XML files contained in ```<xml_input_path>``` in ```<output_path>```. It supports two optional parameters:  

* If the third parameter is True (default: True), the axes are removed from the plot; otherwise they are kept;  
* If the fourth parameter is True (default: False), the topological room graph is drawn on top of the map; otherwise, it is not drawn.   

### plot_MIT.py
Syntax: ```python plot_GT.py <xml_input_path> <output_path> [True|False]```  
Usage: plots the XML files contained in ```<xml_input_path>``` in ```<output_path>```. If the third parameter is True (default: True), the axes are removed from the plot; otherwise they are kept.

### rescaler.py
Syntax: ```python rescaler.py <xml_input_path> <xml_output_path> <scale>```  
Usage: given an XML input path, it rescales all XML files in it by a factor of ```<scale>```, intended as a magnifying effect on the amount of pixels. For instance, if the original XML file has a scale of 1 pixel = 10 centimeters and a line is 200 pixels long, a scale of 2 will have the effect of turning the XML scale to 1 pixel = 5 centimeters long and the line length will be doubled to 400 pixels. It is a necessary preprocessing step in order to plot higher resolution images. It works on both "standard" XML files and MIT XML files, provided that the latter have already been preprocessed with the addMITScale.py script.

### writecsv.py
Syntax: ```python writecsv.py <runs_output_folder>```  
Usage: given the general runs output folder, i.e. the one containing all the explored datasets in it, it produces a summary csv file containing, for each run of each dataset, its performance measures.

### writeTextOnImage.py
Syntax: ```python writeTextonImage.py <folder_of_individual_output_run>```  
Usage: this module is part of the RPPF autonomous exploration system and is not meant to be invoked manually. It takes the last available map snapshot from the Maps folder within ```<folder_of_individual_output_run>``` and overlays it with the value of the mean translation error, as computed by the Freiburg Metric Evaluator on the randomly sampled relations. 
Under normal conditions, there is no need to manually execute this component, as it is automatically invoked by generateAll.py at the end of its computation. However, it can also be executed manually.

### xmlToWorld.py
Syntax: ```python xmlToWorld.py <xml_input_folder> <world_output_folder>```  
Usage: for each XML file inside the specified ```<xml_input_folder>```, this tool produces a corresponding .world file inside ```<world_output_folder>```.