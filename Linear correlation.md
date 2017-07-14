# Linear correlation method

## Background
Linear correlation is the simplest kind of correlation between two variables, as it simply expresses whether or not the co-evolution of two variables can be described by a linear law.

## Description
The analysis consists of four steps:  

1. Computation of the metric evaluator performance measures  
2. Collection of the metric evaluator performance statistics  
3. Extraction of the geometrical features  
4. Correlation  

### Computation of the metric evaluator performance measures
The goal of this phase is to compute a set of measures that summarise the performance of a given SLAM algorithm on each dataset, as described by the Freiburg metric evaluator.     
For each dataset in the collection, several stage simulation runs are performed. Each of them is then evaluated by the metric evaluator, computing both translational and rotational errors, in the following way:

1. A first evaluation is performed on a reduced set of 500 randomly extracted relations to assess the error variance;   
2. A new evaluation is performed on a more comprehensive set that contains a number of randomly extracted relations that is proportional to the estimated error variance.

As a result of these two operations, we obtain the following performance statistics: mean, standard deviation, min, max for both translational and rotational error. The number of sampled relations is also recorded.  

From now on, we only consider mean and standard deviation of both the translational and rotational error, together with the cardinality of the random set of relations, as the min and max values are not so informative. 

### Collection of the metric evaluator performance statistics
While the first phase only dealt with the computation of the metric evaluator performance measures on individual runs, the goal of this phase is to collect summarised statistics about a whole dataset, aggregating over the results of all the runs of each dataset. 
More specifically, the tool collects the mean value and standard deviation of both the translational and the rotational error of each run, as computed on a randomly sampled subset of relations, and also keeps track of the number of samples used to compute them. 
Afterwards, for each dataset, mean and standard deviation among all runs are computed for all the previously collected metrics.  

The result of this phase is a series of statistics that concisely describe the average performance of the given SLAM algorithm on each dataset and that are denoted as following:  

* transError.mean.mean is the average of the means of the translational error of all the runs  
* transError.mean.std is the standard deviation of the means of the translational error of all the runs  
* transError.std.mean is the average of the standard deviations of the translational error of all the runs  
* transError.std.std is the standard deviation of the standard deviations of the translational error of all the runs  
* transError.numSamples.mean is the average of the number of sampled relations for the translational error of all the runs  
* transError.numSamples.std is the standard deviation of the number of sampled relations for the translational error of all the runs  
* rotError.mean.mean is the average of the means of the rotational error of all the runs  
* rotError.mean.std is the standard deviation of the means of the rotational error of all the runs  
* rotError.std.mean is the average of the standard deviations of the rotational error of all the runs  
* rotError.std.std is the standard deviation of the standard deviations of the rotational error of all the runs  
* rotError.numSamples.mean is the average of the number of sampled relations for the rotational error of all the runs  
* rotError.numSamples.std is the standard deviation of the number of sampled relations for the rotational error of all the runs  

### Extraction of the geometrical features
The goal of this phase is to extract a number of relevant geometrical features from the ground truth image of a dataset, in order to subsequently try to correlate them with the previously collected performance metrics.   
In order to do this, the tool invokes an existing layout extractor framework on each ground truth dataset image, obtaining an XML file that describes the structure of the analysed environment in terms of walls and rooms.   

From this XML file, our tool extracts a variety of metrics, both at a local and at a global level.  
From a local perspective, we collect the perimeter, area, longestWall/shortestWall ratio of each room - both for the room polygon and for its approximating bounding box (potentially useful for non-rectangular rooms).  
At a global level, we collect the perimeter, area, longestWall/shortestWall ratio and the number of rooms of the whole floor.

### Correlation
In this phase, the tool performs an extremely basic and rough correlation between the extracted geometrical features of each dataset and its performance, trying to seek a linear law.  
For local features, an average over all the rooms is performed.  

Geometrical features and performance metrics are both considered "as is" and after a function transformation; for instance, the tool will not only try to correlate <numRooms, transError.mean.mean>, but also <log(numRooms), transError.mean.mean>, according to a series of specified candidate functions. This is done in an attempt to look for non-linear correlation while keeping a linear framework.  

For each pair <predictor, performance> we obtain a Pearson correlation coefficient and a p-value that expresses the likelihood of obtaining the observed behavior if the data is uncorrelated, i.e. the lower the p-value, the higher the likelihood of correlation. We also plot the points on a graph together with the regression line, but only if the Pearson correlation coefficient is above a given threshold (0.5).