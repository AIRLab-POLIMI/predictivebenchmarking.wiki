# Tools usage

## Introduction
This wiki page describes the syntax and proper usage of each of the tools that form the Robotic Performance Prediction Framework (RPPF). The tools list is organized in sections according to the directory each tool belongs to; within each section, the tools are listed in alphabetical order. 

## python

### addMITScale.py
Syntax: ```python addMITScale.py <xml_input_path> <xml_output_path>```  
Usage: this tool adds to each MIT dataset XML file stored in ```<xml_input_path>``` the missing scale parameter (which for MIT is 1 pixel = 1 meter) and stores the modified XML files in ```<xml_output_path>```
