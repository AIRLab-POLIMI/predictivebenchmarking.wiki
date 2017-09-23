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

1. A first evaluation is performed on a reduced set of **500** randomly extracted relations to assess the error variance;   
2. A new evaluation is performed on a more comprehensive set that contains a number of randomly extracted relations that is proportional to the estimated error variance.

As a result of these two operations, we obtain the following performance statistics: **mean, standard deviation, min, max** for both **translational** and **rotational** error. The **number of sampled relations** is also recorded.  

From now on, **we only consider mean and standard deviation of both the translational and rotational error**, together with the cardinality of the random set of relations, as the min and max values are not so informative. 

### Collection of the metric evaluator performance statistics
While the first phase only dealt with the computation of the metric evaluator performance measures on individual runs, the goal of this phase is to collect summarised statistics about a whole dataset, aggregating over the results of all the runs of each dataset. 
More specifically, the tool collects the **mean value and standard deviation of both the translational and the rotational error** of each run, as computed on a randomly sampled subset of relations, and also keeps track of the **number of samples** used to compute them. 
Afterwards, for each dataset, **mean and standard deviation** among all runs are computed for all the previously collected metrics.  

The result of this phase is a series of statistics that concisely describe the average performance of the given SLAM algorithm on each dataset and that are denoted as following:  

* **transError.mean.mean** is the average of the means of the translational error of all the runs  
* **transError.mean.std** is the standard deviation of the means of the translational error of all the runs  
* **transError.std.mean** is the average of the standard deviations of the translational error of all the runs  
* **transError.std.std** is the standard deviation of the standard deviations of the translational error of all the runs  
* **transError.numSamples.mean** is the average of the number of sampled relations for the translational error of all the runs  
* **transError.numSamples.std** is the standard deviation of the number of sampled relations for the translational error of all the runs  
* **rotError.mean.mean** is the average of the means of the rotational error of all the runs  
* **rotError.mean.std** is the standard deviation of the means of the rotational error of all the runs  
* **rotError.std.mean** is the average of the standard deviations of the rotational error of all the runs  
* **rotError.std.std** is the standard deviation of the standard deviations of the rotational error of all the runs  
* **rotError.numSamples.mean** is the average of the number of sampled relations for the rotational error of all the runs  
* **rotError.numSamples.std** is the standard deviation of the number of sampled relations for the rotational error of all the runs  

### Extraction of the geometrical features
The goal of this phase is to extract a number of relevant geometrical features from the ground truth image of a dataset, in order to subsequently try to correlate them with the previously collected performance metrics.   
In order to do this, the tool invokes an existing layout extractor framework on each ground truth dataset image, obtaining an XML file that describes the structure of the analysed environment in terms of walls and rooms.   

From this XML file, our tool extracts a variety of metrics, both at a **local** and at a **global** level.  
From a local perspective, we collect the **perimeter, area, longestWall/shortestWall ratio of each room** - both for the room polygon and for its approximating bounding box (potentially useful for non-rectangular rooms).  
At a global level, we collect the **perimeter, area, longestWall/shortestWall ratio and the number of rooms of the whole floor**.

### Extraction of the topological features
In addition to the geometrical features extracted in the previous step, we also exploit the same layout extractor framework to obtain some information about the topology of each environment.  
The starting point is the same as before, but instead of just identifying rooms as separate entities we now build a full topological graph, where each room is a node and and an edge between any two nodes represents the existence of a door or passage between the two corresponding rooms.  
The algorithm receives in input the list of identified rooms and the ground truth image of each dataset and proceeds in two steps:   

* First, it identifies bordering rooms, i.e. rooms that share a wall. This is accomplished by creating a rectangle that is half a meter wide/long (according to the orientation of the wall) for each wall of each room and looking for intersections between walls belonging to different rooms.
* Second, it classifies bordering rooms between connected rooms, i.e. rooms that are directly reachable from one another through a door or a passage, and plain bordering rooms, i.e. rooms that just happen to be neighbors but with no direct connection between them. This is accomplished by creating a masked version of the ground truth image in which only the area associated with the two rooms is left visible, while everything else is set to black, and performing a floodfill from the representative point of one of the two rooms. If the representative point of the other room gets colored, then the two rooms are connected.

Once the topological graph has been identified, we are able to extract several features that can potentially help us create a better model: radius, diameter, average shortest path length, number of nodes, number of edges, density, average and standard deviation of betweenness/closeness/eigenvector/katz centrality.

### Extraction of the voronoi features
Finally, we also build for each dataset a voronoi graph that essentially acts as a skeletonized version of the environment. The graph is built starting from a ground truth image of the environment according to the algorithm implemented by [inserire nomi paper bormann] in the ipa_room_segmentation ROS package.  
Once the graph is visually extracted as an image, we then apply several post processing measures to shrink it down to an actual usable graph:  

* first, we use opencv to perform a dilation operation on the voronoi graph image
* then, we run skimage skeletonization method on top of the dilated image to reconstruct a version of the voronoi graph image where each line is exactly one pixel wide with no imperfections
* after that, we consider each pixel as a node and we add an edge between two nodes if the two corresponding pixels are close to each other (meaning that one sits within the 3x3 pixel area centered around the other)
* as this still produces a huge graph, we perform a first stage of graph sparsification by removing all 'pass-through' nodes, i.e. nodes that have exactly two neighbors, replacing them with an edge that connects their neighbors whose weight is the sum of the weights of the original edges it's replacing. 
* finally, we apply a node contraction/clustering algorithm in which nodes that correspond to pixels that are geometrically closer than 0.2 meters in the voronoi graph image are fused together in a single representative node

Once the voronoi graph has been identified, we are able to extract the same set of features that we also extracted for the topological graph: radius, diameter, average shortest path length, number of nodes, number of edges, density, average and standard deviation of betweenness/closeness/eigenvector/katz centrality.  

With the voronoi graph, however, we can also do something much more ambitious: we can try to approximate the real path followed by the robot in the stage simulation with a custom graph exploration strategy.  

### Voronoi exploration algorithm
```python
''' Explore the voronoi graph; return the total amount of travelled distance and the sum of the visits
of the top N visited nodes.''' 
def exploreVoronoiGraph(VG, TG, myDataset, image, gtImage, start, voronoiNodesMap, voronoiNodesReverseMap, laserLength, scale, speed, topNVisitedNodes):
	# set every node as 'not seen' and with zero visits
	initNodeVisitedStatus(VG)
	# initialize counting variables
	height, width = image.shape
	totalNodes = len(VG.nodes())
	currentPixel = start
	numVisitedNodes = 0
	numSeenNodes = 0
	totalDistance = 0
	# line-of-sight: identify and mark as 'seen' the pixels that are visible from the current location
	visibleNodes, nseen = lineOfSight(VG, TG, image, gtImage, totalNodes, currentPixel, (currentPixel[0]+1,currentPixel[1]), voronoiNodesMap, voronoiNodesReverseMap, laserLength)
	numSeenNodes += nseen
	# we proceed until we've seen every single node of the graph 
	while numSeenNodes < totalNodes:
		# and until then, we keep looking for the next frontier (shortest euclidean distance from current location)
		nearestPixel = retrieveNearestFrontier(image, currentPixel)
		nearestNode = voronoiNodesMap[height-nearestPixel[0], nearestPixel[1]]
		currentNode = voronoiNodesMap[height-currentPixel[0], currentPixel[1]]
		# then, we follow the shortest path that connects our current location to the identified frontier
		shortest_path = nx.shortest_path(VG, currentNode, nearestNode)
		for n in shortest_path:
			# each node of the path gets visited and its neighboring nodes in line-of-sight are marked as 'seen'
			previousPixel = currentPixel
			previousNode = currentNode
			currentPixel = (height-voronoiNodesReverseMap[n][0],voronoiNodesReverseMap[n][1])
			currentNode = n
			visibleNodes, nseen = lineOfSight(VG, TG, image, gtImage, totalNodes,currentPixel, previousPixel, voronoiNodesMap, voronoiNodesReverseMap, laserLength)
			# add to the number of seen nodes the new ones we have actually seen in line of sight
			numSeenNodes += nseen
			# and increase the number of times this current node has been visited
			VG.node[n]['nvisits'] += 1
			numVisitedNodes += 1
			# finally, increase the total travelled distance by the amount joining two consecutive nodes on the path
			totalDistance += node_distance(VG,previousNode,currentNode)
		currentPixel = nearestPixel
	return totalDistance/scale, sum(getTopVisitedNodes(VG,topNVisitedNodes))

''' Retrieve pixels that are visible in line-of-sight given the current robot location and orientation;
then, set them to gray, set the corresponding nodes as seen and return them.'''
def lineOfSight(VG, TG, image, gtImage, totalNodes, currentPixel, previousPixel, voronoiNodesMap, voronoiNodesReverseMap, laserLength):
	height, width = image.shape
	visiblePixels = retrieveVisiblePixels(TG, image, gtImage, totalNodes, currentPixel, previousPixel, laserLength)
	visibleNodes = pixelsToNodes(visiblePixels, voronoiNodesMap, height)
	markVisiblePixelsAsVisited(image, visiblePixels)
	nseen = markVisibleNodesAsVisited(VG, visibleNodes)
	return visibleNodes, nseen

''' Return the nearest frontier, in euclidean distance, from the current robot location.''' 
def retrieveNearestFrontier(img, currentPixel):
    black_pixels = np.argwhere(img == 0)
    distances = np.sqrt((black_pixels[:,0] - currentPixel[0]) ** 2 + (black_pixels[:,1] - currentPixel[1]) ** 2)
    nearest_index = np.argmin(distances)
    return black_pixels[nearest_index]

''' Retrieves all pixels that are within a certain range from the current pixel and that
are within the simulated field of view of the laser scanner. '''
def retrieveNearbyPixels(TG, image, currentPixel, previousPixel, laserLength):
	# Retrieve all black pixels (black = occupied)
	black_pixels = np.argwhere(image == 0)
	# Compute the orientation of the robot
	ref_angle = math.atan2(currentPixel[0]-previousPixel[0], currentPixel[1]-previousPixel[1])
	# Correct for negative angles
	if ref_angle < 0:
		ref_angle += 2*np.pi
	# Compute the distance between the current pixel and every other black pixel
	distances = np.sqrt((black_pixels[:,0] - currentPixel[0]) ** 2 + (black_pixels[:,1] - currentPixel[1]) ** 2)
	# Compute the relative orientation 
	angles = np.arctan2(black_pixels[:,0] - currentPixel[0], black_pixels[:,1]-currentPixel[1])
	angles = [a if a > 0 else a+2*np.pi for a in angles]
	lgt = len(distances)
	# Return only those pixels that are within the laser range and field of view
	indices = [i for i in range(0, lgt) if distances[i] < laserLength and (np.pi - math.fabs(math.fabs(ref_angle - angles[i]) - np.pi))<3.0/4.0*np.pi]
	return black_pixels[indices]

''' Retrieves all pixels that are visible from the current robot location and orientation.
A pixel is considered to be visible if three conditions hold:
- it is within the laser range
- it is within the laser field of view
- there are no other black pixels on the line connecting it to the current robot location '''
def retrieveVisiblePixels(TG, image, gtImage, totalNodes, currentPixel, previousPixel, laserLength):
	height, width = image.shape
	# Retrieve candidate pixels 
	nearbyPixels = retrieveNearbyPixels(TG, image, currentPixel, previousPixel, laserLength)
	visiblePixels = []
	# If two black pixels are visible from each other, it means no other obstacle (black pixel) stands
	# between them
	for p in nearbyPixels:
		pixelsAlongLine = createLineIterator([currentPixel[1],currentPixel[0]],[p[1],p[0]],gtImage)
		black_pixels = np.argwhere(pixelsAlongLine == 0)
		if len(black_pixels)==0:
			visiblePixels.append(p)
	return visiblePixels
```

### Correlation
For each of the extracted features, be them geometrical, topological or voronoi-based, the tool verifies the degree of linear correlation with respect to each of the previosly mentioned performance metrics. 
For local features, an average over all the rooms is performed.  

Both the dependent and the independent variable are considered "as is", meaning that no further function transformations are applied. This is a deliberate choice, motivated by two main reasons:  
- for a human, it's quite easy to instictively look for non-linear patterns; we can exploit this to perform a high-level visual inspection of the plots to choose the most promising ones  
- for a computer, it's better to employ more powerful methods to look for non-linearity; i.e. SVMs with non-linear kernels, Neural Networks, etc.  

For each pair <predictor, performance> we obtain an **r-squared coefficient** that expresses the amount of variance that is captured by the model. Ideal performance is +1, in which case the dependent variable variance is completely explained by the independent variable; negative values are possible with no lower bound. We also plot the points on a graph together with the regression line.  

The same framework is also used for multiple variable linear regression to assess whether the addition of extra information is helpful in providing better results. The usage of the r-squared coefficient as a correlation metric allows us to easily compare the performance of the multiple varable model with the performance of a plain, single independent variable model. However, in this case a plot is not available.  

### Validation
To validate the quality of our models and estimate how much they are prone to overfitting, we use 5-fold cross validation as a first way to check how much the r-squared estimate varies as we train several models with a slightly different training set.  

## Status
With respect to our original assessment of the situation, we now have much more data to draw conclusions upon.  

At the moment, statistics are computed on a dataset of 1981 runs distributed over a dataset of 73 different buildings, none of which include furnitures to avoid drawing unreliable conclusions due to the mixed nature of the dataset. A separate evaluation of environments containing furnitures could be carried out later on. This amounts to about 27 runs per dataset.  

A manual inspection of the runs has shown that, with few exceptions, the performance is quite stable across different runs on the same environment. Though the variance is not constant, the majority of the datasets have a standard deviation of the mean transitional error among their runs that is under 0.15 meters, going as low as 0.05-0.1 meters, and a standard deviation of the mean rotational error under 0.002 radian (0.11 degrees). Given the gaussian distribution of the sample mean, this implies that we can estimate the true mean transational error with a confidence level of 95% and an error of +-0.05 meters using 30 runs per dataset (which is close to what we have now). Of course, if we could gather more runs per dataset we could have a more precise estimate, which could be beneficial given that we are dealing with very small numbers - but it's still rather significant as it is now.  

To the moment, we have explored only the possibility of linear correlation between pairs of variable and did some initial work regarding multiple variables correlation, which leaves open the possibility of expanding to the non-linear realm, for instance using SVMs.   

Here's a summary of the discoveries we have made so far:

* almost all the individual metrics, be them geometrical, topological or voronoi-based, show very low levels of correlation, with r-squared coefficients below 0.35. Among them, the number of nodes and edges of the voronoi graph and the number of rooms are among the best performing, with an r-squared around 0.32. The geometrical features such as area, perimeter and roomPerimeter (the sum of the perimeters of all the rooms) are performing particularly bad, with r-squared value below 0.15.  
* the measures of total time and total length show quite strong signs of correlation both with the average of the mean transational errors and the average of the standard deviations of the transational error, with r-squared coefficients in the range of 0.7-0.8. The correlation also appears visually quite strong, with points being more concentrated around the central axis.  
* similarly good results are obtained by computing the total travelled distance on the voronoi graph, which show r-squared coefficients of 0.65 and 0.68 for transError.std.mean and transError.mean.mean respectively. This is also visually quite good, with points being concentrated around the central axis.  
* finally, the best results are obtained using a multiple variable linear model with 3 independent variables, which are the total travelled distance on the voronoi graph, the number of edges of the voronoi graph and the sum of the visits of the top-10 most visited nodes of the voronoi graph during its exploration. This obtains an r-squared coefficient of 0.77 with respect to transError.mean.mean.   

It is important to highlight that these results remain quite stable even when changing the composition of the datasets with cross-validation. Considering in particular the multiple variable linear model, the computation of the r-squared metric on the unused fold of each iteration of the 5-fold cross validation method shows r-squared values that are consistently above 0.65 and, on average, in the 0.7-0.75 range. This suggests that the multiple variable linear model is actually capturing a real phenomenon, and not just the random effect of some particularly lucky combination of datasets.  

Interestingly, there doesn't seem to be a significant amount of rotational error, as the vast majority of the datasets exhibit values below 0.015 radians (0.85 degrees). Contraty to the transational error, its distribution doesn't seem to be linked to any of the analysed features as well.  

Finally, it is worth remarking that all simulations have been performed from scratch on the same computer with the same configuration and that plenty of hardware resources were assigned to each virtual machine to avoid introducing errors unrelated to the dataset complexity.  

## Results plots
Here are the plots of all the tested <predictor, performance> pairs in alphabetical order.  

![](plots/correlation/traversalTime-transError.numSamples.std.png)
![](plots/correlation/topology_std_betweenness_centrality-transError.mean.mean.png)
![](plots/correlation/voronoi_avg_betweenness_centrality-rotError.numSamples.mean.png)
![](plots/correlation/perimeter-rotError.mean.mean.png)
![](plots/correlation/voronoi_avg_closeness_centrality-rotError.numSamples.std.png)
![](plots/correlation/topology_avg_katz_centrality-transError.std.mean.png)
![](plots/correlation/traversalTime-transError.std.std.png)
![](plots/correlation/totalTime-rotError.numSamples.std.png)
![](plots/correlation/voronoi_std_closeness_centrality-rotError.mean.mean.png)
![](plots/correlation/topology_std_betweenness_centrality-transError.numSamples.std.png)
![](plots/correlation/voronoi_avg_betweenness_centrality-transError.numSamples.mean.png)
![](plots/correlation/voronoi_std_closeness_centrality-transError.numSamples.mean.png)
![](plots/correlation/avgRoomWallRatio-rotError.numSamples.std.png)
![](plots/correlation/voronoi_avg_katz_centrality-transError.mean.std.png)
![](plots/correlation/voronoi_avg_betweenness_centrality-rotError.numSamples.std.png)
![](plots/correlation/avgRoomPerimeter-rotError.numSamples.mean.png)
![](plots/correlation/voronoi_std_betweenness_centrality-rotError.numSamples.std.png)
![](plots/correlation/voronoi_diameter-rotError.std.std.png)
![](plots/correlation/topology_avg_betweenness_centrality-rotError.std.std.png)
![](plots/correlation/voronoi_std_eigenvector_centrality-transError.mean.mean.png)
![](plots/correlation/topology_std_eigenvector_centrality-rotError.std.std.png)
![](plots/correlation/totalTime-transError.std.std.png)
![](plots/correlation/voronoi_radius-transError.mean.std.png)
![](plots/correlation/wallRatio-rotError.numSamples.mean.png)
![](plots/correlation/topology_edges-transError.mean.std.png)
![](plots/correlation/topology_avg_shortest_path_length-transError.mean.mean.png)
![](plots/correlation/topology_std_closeness_centrality-transError.numSamples.std.png)
![](plots/correlation/voronoi_edges-rotError.numSamples.mean.png)
![](plots/correlation/voronoi_edges-transError.mean.mean.png)
![](plots/correlation/topology_avg_shortest_path_length-rotError.numSamples.mean.png)
![](plots/correlation/voronoi_avg_betweenness_centrality-transError.numSamples.std.png)
![](plots/correlation/avgRoomArea-rotError.numSamples.std.png)
![](plots/correlation/topology_std_betweenness_centrality-rotError.std.mean.png)
![](plots/correlation/avgRoomPerimeter-rotError.numSamples.std.png)
![](plots/correlation/topology_std_betweenness_centrality-rotError.numSamples.mean.png)
![](plots/correlation/wallRatio-transError.std.mean.png)
![](plots/correlation/totalTime-transError.mean.std.png)
![](plots/correlation/topology_std_eigenvector_centrality-rotError.mean.mean.png)
![](plots/correlation/voronoi_avg_eigenvector_centrality-transError.numSamples.std.png)
![](plots/correlation/totalLength-rotError.numSamples.mean.png)
![](plots/correlation/wallRatio-transError.numSamples.std.png)
![](plots/correlation/numRooms-transError.mean.mean.png)
![](plots/correlation/voronoi_std_katz_centrality-transError.mean.mean.png)
![](plots/correlation/voronoi_density-rotError.numSamples.mean.png)
![](plots/correlation/topology_std_betweenness_centrality-rotError.mean.std.png)
![](plots/correlation/area-rotError.std.mean.png)
![](plots/correlation/topology_density-transError.std.std.png)
![](plots/correlation/voronoi_density-transError.std.std.png)
![](plots/correlation/voronoi_diameter-transError.numSamples.std.png)
![](plots/correlation/voronoi_nodes-transError.numSamples.mean.png)
![](plots/correlation/topology_avg_shortest_path_length-transError.std.std.png)
![](plots/correlation/voronoi_std_eigenvector_centrality-rotError.numSamples.std.png)
![](plots/correlation/voronoi_nodes-transError.mean.std.png)
![](plots/correlation/topology_radius-rotError.std.std.png)
![](plots/correlation/voronoi_std_betweenness_centrality-rotError.std.mean.png)
![](plots/correlation/totalLength-rotError.numSamples.std.png)
![](plots/correlation/topology_edges-rotError.numSamples.mean.png)
![](plots/correlation/topology_std_closeness_centrality-transError.std.std.png)
![](plots/correlation/totalLength-transError.mean.mean.png)
![](plots/correlation/topology_avg_betweenness_centrality-rotError.mean.mean.png)
![](plots/correlation/totalTime-transError.mean.mean.png)
![](plots/correlation/totalLength-rotError.std.std.png)
![](plots/correlation/topology_density-transError.std.mean.png)
![](plots/correlation/topology_diameter-rotError.numSamples.mean.png)
![](plots/correlation/voronoi_avg_shortest_path_length-transError.numSamples.std.png)
![](plots/correlation/topology_std_closeness_centrality-rotError.mean.std.png)
![](plots/correlation/topology_edges-transError.numSamples.std.png)
![](plots/correlation/voronoi_avg_closeness_centrality-transError.numSamples.mean.png)
![](plots/correlation/topology_density-rotError.numSamples.std.png)
![](plots/correlation/numRooms-transError.numSamples.mean.png)
![](plots/correlation/avgRoomArea-transError.numSamples.mean.png)
![](plots/correlation/voronoi_nodes-rotError.mean.mean.png)
![](plots/correlation/topology_diameter-transError.mean.mean.png)
![](plots/correlation/voronoi_std_betweenness_centrality-transError.std.std.png)
![](plots/correlation/topology_edges-transError.mean.mean.png)
![](plots/correlation/topology_std_closeness_centrality-transError.std.mean.png)
![](plots/correlation/avgRoomArea-transError.mean.mean.png)
![](plots/correlation/wallRatio-transError.std.std.png)
![](plots/correlation/topology_std_katz_centrality-rotError.numSamples.mean.png)
![](plots/correlation/voronoi_avg_shortest_path_length-transError.std.std.png)
![](plots/correlation/totalLength-rotError.std.mean.png)
![](plots/correlation/topology_diameter-transError.std.std.png)
![](plots/correlation/voronoi_nodes-rotError.mean.std.png)
![](plots/correlation/topology_std_closeness_centrality-rotError.std.std.png)
![](plots/correlation/topology_avg_betweenness_centrality-transError.numSamples.std.png)
![](plots/correlation/voronoi_density-rotError.numSamples.std.png)
![](plots/correlation/voronoi_edges-transError.numSamples.std.png)
![](plots/correlation/wallRatio-transError.mean.mean.png)
![](plots/correlation/wallRatio-rotError.mean.mean.png)
![](plots/correlation/traversalTime-rotError.mean.mean.png)
![](plots/correlation/voronoi_density-transError.numSamples.mean.png)
![](plots/correlation/voronoi_avg_betweenness_centrality-rotError.mean.mean.png)
![](plots/correlation/voronoi_avg_closeness_centrality-rotError.std.mean.png)
![](plots/correlation/topology_avg_betweenness_centrality-rotError.mean.std.png)
![](plots/correlation/voronoi_avg_closeness_centrality-transError.numSamples.std.png)
![](plots/correlation/voronoi_avg_betweenness_centrality-transError.mean.mean.png)
![](plots/correlation/voronoi_std_katz_centrality-transError.mean.std.png)
![](plots/correlation/topology_avg_eigenvector_centrality-rotError.numSamples.mean.png)
![](plots/correlation/avgRoomWallRatio-rotError.mean.std.png)
![](plots/correlation/topology_avg_katz_centrality-rotError.numSamples.std.png)
![](plots/correlation/topology_avg_katz_centrality-rotError.mean.mean.png)
![](plots/correlation/area-transError.mean.mean.png)
![](plots/correlation/voronoi_avg_eigenvector_centrality-rotError.numSamples.mean.png)
![](plots/correlation/topology_nodes-rotError.std.mean.png)
![](plots/correlation/voronoi_diameter-transError.std.std.png)
![](plots/correlation/topology_std_eigenvector_centrality-rotError.std.mean.png)
![](plots/correlation/topology_std_katz_centrality-rotError.mean.std.png)
![](plots/correlation/avgRoomPerimeter-transError.numSamples.mean.png)
![](plots/correlation/avgRoomPerimeter-transError.numSamples.std.png)
![](plots/correlation/topology_nodes-rotError.numSamples.std.png)
![](plots/correlation/voronoi_radius-rotError.numSamples.mean.png)
![](plots/correlation/topology_std_closeness_centrality-rotError.std.mean.png)
![](plots/correlation/topology_std_closeness_centrality-rotError.numSamples.std.png)
![](plots/correlation/topology_std_closeness_centrality-transError.mean.mean.png)
![](plots/correlation/perimeter-transError.numSamples.mean.png)
![](plots/correlation/voronoi_nodes-transError.std.std.png)
![](plots/correlation/numRooms-transError.mean.std.png)
![](plots/correlation/perimeter-transError.mean.std.png)
![](plots/correlation/wallRatio-transError.mean.std.png)
![](plots/correlation/totalTime-transError.numSamples.std.png)
![](plots/correlation/topology_avg_eigenvector_centrality-transError.std.std.png)
![](plots/correlation/voronoi_density-rotError.std.std.png)
![](plots/correlation/area-transError.std.std.png)
![](plots/correlation/topology_std_closeness_centrality-rotError.mean.mean.png)
![](plots/correlation/avgRoomPerimeter-transError.std.std.png)
![](plots/correlation/voronoi_std_closeness_centrality-rotError.std.std.png)
![](plots/correlation/topology_diameter-rotError.std.std.png)
![](plots/correlation/voronoi_avg_closeness_centrality-rotError.numSamples.mean.png)
![](plots/correlation/voronoi_avg_eigenvector_centrality-transError.numSamples.mean.png)
![](plots/correlation/voronoi_avg_eigenvector_centrality-transError.std.mean.png)
![](plots/correlation/wallRatio-rotError.numSamples.std.png)
![](plots/correlation/voronoi_std_betweenness_centrality-rotError.mean.mean.png)
![](plots/correlation/topology_std_katz_centrality-rotError.std.std.png)
![](plots/correlation/topology_avg_katz_centrality-transError.numSamples.std.png)
![](plots/correlation/voronoi_avg_eigenvector_centrality-rotError.std.mean.png)
![](plots/correlation/voronoi_avg_katz_centrality-transError.std.std.png)
![](plots/correlation/topology_radius-rotError.numSamples.mean.png)
![](plots/correlation/topology_std_eigenvector_centrality-transError.std.mean.png)
![](plots/correlation/totalTime-rotError.numSamples.mean.png)
![](plots/correlation/voronoi_std_eigenvector_centrality-transError.numSamples.mean.png)
![](plots/correlation/voronoi_avg_katz_centrality-transError.numSamples.mean.png)
![](plots/correlation/roomPerimeter-transError.numSamples.mean.png)
![](plots/correlation/voronoi_avg_closeness_centrality-transError.mean.std.png)
![](plots/correlation/voronoi_radius-transError.numSamples.mean.png)
![](plots/correlation/voronoi_avg_closeness_centrality-transError.std.mean.png)
![](plots/correlation/voronoi_nodes-rotError.numSamples.mean.png)
![](plots/correlation/topology_nodes-transError.numSamples.mean.png)
![](plots/correlation/voronoi_radius-transError.std.mean.png)
![](plots/correlation/voronoi_avg_katz_centrality-rotError.std.std.png)
![](plots/correlation/perimeter-transError.mean.mean.png)
![](plots/correlation/voronoi_edges-transError.mean.std.png)
![](plots/correlation/topology_std_katz_centrality-rotError.numSamples.std.png)
![](plots/correlation/voronoi_avg_katz_centrality-rotError.mean.mean.png)
![](plots/correlation/voronoi_edges-transError.std.std.png)
![](plots/correlation/perimeter-transError.numSamples.std.png)
![](plots/correlation/topology_avg_shortest_path_length-transError.std.mean.png)
![](plots/correlation/voronoi_diameter-transError.mean.std.png)
![](plots/correlation/topology_avg_eigenvector_centrality-transError.mean.mean.png)
![](plots/correlation/voronoi_edges-rotError.mean.std.png)
![](plots/correlation/topology_std_betweenness_centrality-rotError.std.std.png)
![](plots/correlation/topology_avg_betweenness_centrality-rotError.numSamples.std.png)
![](plots/correlation/voronoi_std_eigenvector_centrality-transError.mean.std.png)
![](plots/correlation/voronoi_std_katz_centrality-transError.numSamples.mean.png)
![](plots/correlation/topology_avg_closeness_centrality-rotError.numSamples.mean.png)
![](plots/correlation/voronoi_std_eigenvector_centrality-rotError.numSamples.mean.png)
![](plots/correlation/roomPerimeter-transError.std.mean.png)
![](plots/correlation/topology_std_closeness_centrality-rotError.numSamples.mean.png)
![](plots/correlation/avgRoomArea-transError.numSamples.std.png)
![](plots/correlation/voronoi_avg_eigenvector_centrality-rotError.std.std.png)
![](plots/correlation/voronoi_std_eigenvector_centrality-rotError.mean.std.png)
![](plots/correlation/topology_std_betweenness_centrality-transError.std.mean.png)
![](plots/correlation/voronoi_avg_shortest_path_length-transError.numSamples.mean.png)
![](plots/correlation/topology_avg_closeness_centrality-transError.std.std.png)
![](plots/correlation/totalLength-transError.std.mean.png)
![](plots/correlation/topology_std_closeness_centrality-transError.mean.std.png)
![](plots/correlation/perimeter-rotError.mean.std.png)
![](plots/correlation/perimeter-rotError.std.std.png)
![](plots/correlation/voronoi_edges-transError.numSamples.mean.png)
![](plots/correlation/voronoi_density-rotError.std.mean.png)
![](plots/correlation/voronoi_avg_katz_centrality-transError.mean.mean.png)
![](plots/correlation/topology_avg_eigenvector_centrality-rotError.std.std.png)
![](plots/correlation/wallRatio-rotError.mean.std.png)
![](plots/correlation/topology_nodes-transError.mean.std.png)
![](plots/correlation/voronoi_std_katz_centrality-transError.numSamples.std.png)
![](plots/correlation/perimeter-rotError.std.mean.png)
![](plots/correlation/topology_avg_closeness_centrality-transError.mean.mean.png)
![](plots/correlation/avgRoomArea-rotError.std.mean.png)
![](plots/correlation/voronoi_radius-transError.mean.mean.png)
![](plots/correlation/totalLength-transError.numSamples.mean.png)
![](plots/correlation/voronoi_radius-rotError.mean.std.png)
![](plots/correlation/voronoi_diameter-rotError.mean.std.png)
![](plots/correlation/avgRoomPerimeter-rotError.std.mean.png)
![](plots/correlation/area-rotError.numSamples.std.png)
![](plots/correlation/topology_avg_betweenness_centrality-rotError.std.mean.png)
![](plots/correlation/area-transError.numSamples.mean.png)
![](plots/correlation/perimeter-rotError.numSamples.std.png)
![](plots/correlation/avgRoomWallRatio-transError.mean.mean.png)
![](plots/correlation/topology_avg_closeness_centrality-rotError.mean.mean.png)
![](plots/correlation/voronoi_std_closeness_centrality-rotError.numSamples.mean.png)
![](plots/correlation/voronoi_diameter-transError.mean.mean.png)
![](plots/correlation/voronoi_std_betweenness_centrality-transError.mean.mean.png)
![](plots/correlation/voronoi_std_closeness_centrality-transError.std.mean.png)
![](plots/correlation/avgRoomWallRatio-transError.numSamples.std.png)
![](plots/correlation/traversalTime-rotError.std.std.png)
![](plots/correlation/topology_avg_katz_centrality-transError.mean.std.png)
![](plots/correlation/topology_avg_betweenness_centrality-transError.std.std.png)
![](plots/correlation/topology_edges-rotError.std.mean.png)
![](plots/correlation/voronoi_std_closeness_centrality-rotError.mean.std.png)
![](plots/correlation/traversalTime-transError.mean.std.png)
![](plots/correlation/topology_radius-rotError.mean.mean.png)
![](plots/correlation/topology_diameter-rotError.numSamples.std.png)
![](plots/correlation/topology_density-rotError.std.std.png)
![](plots/correlation/voronoi_radius-rotError.mean.mean.png)
![](plots/correlation/numRooms-rotError.numSamples.std.png)
![](plots/correlation/topology_std_katz_centrality-transError.numSamples.std.png)
![](plots/correlation/roomPerimeter-transError.mean.mean.png)
![](plots/correlation/topology_diameter-rotError.mean.std.png)
![](plots/correlation/totalTime-rotError.std.mean.png)
![](plots/correlation/topology_density-rotError.numSamples.mean.png)
![](plots/correlation/avgRoomWallRatio-rotError.std.mean.png)
![](plots/correlation/topology_radius-transError.std.mean.png)
![](plots/correlation/voronoi_avg_shortest_path_length-rotError.std.mean.png)
![](plots/correlation/topology_std_katz_centrality-transError.numSamples.mean.png)
![](plots/correlation/voronoi_std_closeness_centrality-rotError.std.mean.png)
![](plots/correlation/voronoi_density-transError.mean.mean.png)
![](plots/correlation/topology_edges-transError.numSamples.mean.png)
![](plots/correlation/avgRoomWallRatio-rotError.std.std.png)
![](plots/correlation/topology_avg_katz_centrality-rotError.std.std.png)
![](plots/correlation/voronoi_avg_shortest_path_length-rotError.std.std.png)
![](plots/correlation/topology_avg_katz_centrality-rotError.std.mean.png)
![](plots/correlation/topology_std_betweenness_centrality-transError.std.std.png)
![](plots/correlation/avgRoomPerimeter-transError.mean.mean.png)
![](plots/correlation/topology_std_eigenvector_centrality-rotError.mean.std.png)
![](plots/correlation/topology_nodes-rotError.std.std.png)
![](plots/correlation/voronoi_density-transError.std.mean.png)
![](plots/correlation/topology_edges-transError.std.mean.png)
![](plots/correlation/topology_nodes-transError.mean.mean.png)
![](plots/correlation/traversalTime-transError.mean.mean.png)
![](plots/correlation/voronoi_std_betweenness_centrality-transError.numSamples.mean.png)
![](plots/correlation/voronoi_density-transError.mean.std.png)
![](plots/correlation/topology_avg_closeness_centrality-transError.mean.std.png)
![](plots/correlation/topology_edges-transError.std.std.png)
![](plots/correlation/voronoi_diameter-rotError.numSamples.mean.png)
![](plots/correlation/roomPerimeter-rotError.numSamples.std.png)
![](plots/correlation/topology_avg_betweenness_centrality-rotError.numSamples.mean.png)
![](plots/correlation/topology_avg_katz_centrality-transError.numSamples.mean.png)
![](plots/correlation/topology_diameter-transError.numSamples.mean.png)
![](plots/correlation/topology_avg_katz_centrality-rotError.mean.std.png)
![](plots/correlation/totalLength-transError.mean.std.png)
![](plots/correlation/voronoi_avg_eigenvector_centrality-rotError.mean.mean.png)
![](plots/correlation/topology_avg_eigenvector_centrality-transError.numSamples.std.png)
![](plots/correlation/topology_radius-rotError.std.mean.png)
![](plots/correlation/topology_nodes-rotError.numSamples.mean.png)
![](plots/correlation/voronoi_avg_shortest_path_length-transError.std.mean.png)
![](plots/correlation/numRooms-rotError.numSamples.mean.png)
![](plots/correlation/area-rotError.std.std.png)
![](plots/correlation/voronoi_avg_closeness_centrality-transError.std.std.png)
![](plots/correlation/numRooms-transError.numSamples.std.png)
![](plots/correlation/topology_radius-transError.mean.std.png)
![](plots/correlation/voronoi_diameter-rotError.numSamples.std.png)
![](plots/correlation/avgRoomWallRatio-rotError.mean.mean.png)
![](plots/correlation/voronoi_edges-rotError.std.std.png)
![](plots/correlation/traversalTime-rotError.std.mean.png)
![](plots/correlation/topology_avg_betweenness_centrality-transError.std.mean.png)
![](plots/correlation/topology_radius-transError.numSamples.mean.png)
![](plots/correlation/topology_avg_eigenvector_centrality-transError.numSamples.mean.png)
![](plots/correlation/roomPerimeter-rotError.std.mean.png)
![](plots/correlation/topology_avg_shortest_path_length-transError.numSamples.std.png)
![](plots/correlation/roomPerimeter-rotError.mean.std.png)
![](plots/correlation/voronoi_diameter-rotError.std.mean.png)
![](plots/correlation/roomPerimeter-transError.std.std.png)
![](plots/correlation/totalLength-transError.std.std.png)
![](plots/correlation/voronoi_avg_shortest_path_length-rotError.mean.mean.png)
![](plots/correlation/voronoi_avg_katz_centrality-rotError.std.mean.png)
![](plots/correlation/avgRoomArea-rotError.numSamples.mean.png)
![](plots/correlation/voronoi_std_closeness_centrality-transError.std.std.png)
![](plots/correlation/topology_diameter-rotError.mean.mean.png)
![](plots/correlation/topology_avg_shortest_path_length-transError.mean.std.png)
![](plots/correlation/voronoi_avg_shortest_path_length-rotError.mean.std.png)
![](plots/correlation/topology_std_eigenvector_centrality-transError.numSamples.std.png)
![](plots/correlation/topology_avg_eigenvector_centrality-transError.mean.std.png)
![](plots/correlation/topology_edges-rotError.numSamples.std.png)
![](plots/correlation/topology_avg_closeness_centrality-rotError.numSamples.std.png)
![](plots/correlation/voronoi_avg_closeness_centrality-rotError.mean.mean.png)
![](plots/correlation/traversalTime-rotError.mean.std.png)
![](plots/correlation/voronoi_nodes-transError.std.mean.png)
![](plots/correlation/numRooms-rotError.std.mean.png)
![](plots/correlation/voronoi_avg_shortest_path_length-rotError.numSamples.mean.png)
![](plots/correlation/topology_avg_katz_centrality-transError.std.std.png)
![](plots/correlation/voronoi_nodes-transError.mean.mean.png)
![](plots/correlation/topology_std_eigenvector_centrality-transError.mean.std.png)
![](plots/correlation/topology_std_betweenness_centrality-transError.numSamples.mean.png)
![](plots/correlation/numRooms-rotError.mean.mean.png)
![](plots/correlation/voronoi_diameter-rotError.mean.mean.png)
![](plots/correlation/voronoi_avg_katz_centrality-rotError.mean.std.png)
![](plots/correlation/avgRoomPerimeter-rotError.mean.mean.png)
![](plots/correlation/wallRatio-transError.numSamples.mean.png)
![](plots/correlation/topology_density-rotError.mean.std.png)
![](plots/correlation/topology_nodes-rotError.mean.mean.png)
![](plots/correlation/topology_density-transError.numSamples.std.png)
![](plots/correlation/voronoi_avg_betweenness_centrality-transError.std.mean.png)
![](plots/correlation/avgRoomPerimeter-transError.mean.std.png)
![](plots/correlation/voronoi_avg_closeness_centrality-transError.mean.mean.png)
![](plots/correlation/topology_edges-rotError.mean.std.png)
![](plots/correlation/voronoi_edges-rotError.mean.mean.png)
![](plots/correlation/topology_avg_shortest_path_length-rotError.std.std.png)
![](plots/correlation/avgRoomArea-rotError.mean.mean.png)
![](plots/correlation/voronoi_std_closeness_centrality-transError.numSamples.std.png)
![](plots/correlation/topology_diameter-rotError.std.mean.png)
![](plots/correlation/voronoi_std_betweenness_centrality-transError.mean.std.png)
![](plots/correlation/voronoi_avg_katz_centrality-transError.numSamples.std.png)
![](plots/correlation/voronoi_std_betweenness_centrality-rotError.mean.std.png)
![](plots/correlation/topology_avg_betweenness_centrality-transError.numSamples.mean.png)
![](plots/correlation/voronoi_std_katz_centrality-transError.std.std.png)
![](plots/correlation/totalLength-rotError.mean.std.png)
![](plots/correlation/voronoi_avg_katz_centrality-rotError.numSamples.mean.png)
![](plots/correlation/avgRoomWallRatio-transError.mean.std.png)
![](plots/correlation/topology_std_betweenness_centrality-rotError.mean.mean.png)
![](plots/correlation/perimeter-rotError.numSamples.mean.png)
![](plots/correlation/totalTime-rotError.mean.std.png)
![](plots/correlation/topology_avg_closeness_centrality-rotError.std.std.png)
![](plots/correlation/voronoi_nodes-rotError.numSamples.std.png)
![](plots/correlation/roomPerimeter-rotError.mean.mean.png)
![](plots/correlation/topology_avg_shortest_path_length-rotError.std.mean.png)
![](plots/correlation/avgRoomPerimeter-rotError.mean.std.png)
![](plots/correlation/topology_std_katz_centrality-transError.std.std.png)
![](plots/correlation/voronoi_nodes-transError.numSamples.std.png)
![](plots/correlation/topology_std_katz_centrality-rotError.mean.mean.png)
![](plots/correlation/totalLength-rotError.mean.mean.png)
![](plots/correlation/avgRoomWallRatio-transError.std.mean.png)
![](plots/correlation/topology_avg_shortest_path_length-transError.numSamples.mean.png)
![](plots/correlation/topology_std_katz_centrality-transError.mean.std.png)
![](plots/correlation/voronoi_radius-transError.numSamples.std.png)
![](plots/correlation/topology_radius-transError.mean.mean.png)
![](plots/correlation/totalTime-transError.std.mean.png)
![](plots/correlation/voronoi_std_betweenness_centrality-transError.std.mean.png)
![](plots/correlation/topology_radius-rotError.mean.std.png)
![](plots/correlation/voronoi_avg_closeness_centrality-rotError.mean.std.png)
![](plots/correlation/topology_radius-transError.std.std.png)
![](plots/correlation/traversalTime-rotError.numSamples.std.png)
![](plots/correlation/topology_avg_eigenvector_centrality-rotError.numSamples.std.png)
![](plots/correlation/topology_avg_shortest_path_length-rotError.numSamples.std.png)
![](plots/correlation/area-transError.std.mean.png)
![](plots/correlation/numRooms-rotError.std.std.png)
![](plots/correlation/topology_avg_shortest_path_length-rotError.mean.mean.png)
![](plots/correlation/voronoi_std_betweenness_centrality-transError.numSamples.std.png)
![](plots/correlation/topology_diameter-transError.mean.std.png)
![](plots/correlation/traversalTime-rotError.numSamples.mean.png)
![](plots/correlation/area-transError.numSamples.std.png)
![](plots/correlation/voronoi_std_eigenvector_centrality-rotError.mean.mean.png)
![](plots/correlation/topology_radius-rotError.numSamples.std.png)
![](plots/correlation/avgRoomWallRatio-transError.std.std.png)
![](plots/correlation/voronoi_std_katz_centrality-rotError.mean.std.png)
![](plots/correlation/voronoi_radius-transError.std.std.png)
![](plots/correlation/voronoi_std_katz_centrality-rotError.numSamples.mean.png)
![](plots/correlation/voronoi_std_closeness_centrality-transError.mean.std.png)
![](plots/correlation/topology_std_katz_centrality-transError.mean.mean.png)
![](plots/correlation/avgRoomArea-transError.std.mean.png)
![](plots/correlation/voronoi_avg_betweenness_centrality-transError.std.std.png)
![](plots/correlation/topology_nodes-transError.numSamples.std.png)
![](plots/correlation/voronoi_std_katz_centrality-rotError.std.std.png)
![](plots/correlation/topology_density-transError.numSamples.mean.png)
![](plots/correlation/topology_avg_betweenness_centrality-transError.mean.mean.png)
![](plots/correlation/voronoi_avg_closeness_centrality-rotError.std.std.png)
![](plots/correlation/perimeter-transError.std.std.png)
![](plots/correlation/topology_edges-rotError.std.std.png)
![](plots/correlation/totalTime-transError.numSamples.mean.png)
![](plots/correlation/voronoi_std_closeness_centrality-rotError.numSamples.std.png)
![](plots/correlation/topology_std_eigenvector_centrality-rotError.numSamples.std.png)
![](plots/correlation/voronoi_std_betweenness_centrality-rotError.numSamples.mean.png)
![](plots/correlation/avgRoomWallRatio-transError.numSamples.mean.png)
![](plots/correlation/topology_std_eigenvector_centrality-transError.numSamples.mean.png)
![](plots/correlation/avgRoomArea-rotError.std.std.png)
![](plots/correlation/topology_std_eigenvector_centrality-transError.std.std.png)
![](plots/correlation/voronoi_std_katz_centrality-transError.std.mean.png)
![](plots/correlation/topology_radius-transError.numSamples.std.png)
![](plots/correlation/voronoi_std_katz_centrality-rotError.numSamples.std.png)
![](plots/correlation/avgRoomPerimeter-transError.std.mean.png)
![](plots/correlation/topology_avg_closeness_centrality-transError.numSamples.std.png)
![](plots/correlation/topology_avg_eigenvector_centrality-rotError.mean.mean.png)
![](plots/correlation/voronoi_avg_shortest_path_length-transError.mean.mean.png)
![](plots/correlation/topology_std_eigenvector_centrality-rotError.numSamples.mean.png)
![](plots/correlation/topology_std_betweenness_centrality-rotError.numSamples.std.png)
![](plots/correlation/topology_avg_eigenvector_centrality-rotError.std.mean.png)
![](plots/correlation/topology_nodes-transError.std.mean.png)
![](plots/correlation/topology_avg_shortest_path_length-rotError.mean.std.png)
![](plots/correlation/voronoi_std_eigenvector_centrality-transError.numSamples.std.png)
![](plots/correlation/topology_avg_katz_centrality-rotError.numSamples.mean.png)
![](plots/correlation/voronoi_nodes-rotError.std.std.png)
![](plots/correlation/voronoi_avg_eigenvector_centrality-transError.mean.std.png)
![](plots/correlation/voronoi_avg_katz_centrality-rotError.numSamples.std.png)
![](plots/correlation/voronoi_std_closeness_centrality-transError.mean.mean.png)
![](plots/correlation/topology_std_eigenvector_centrality-transError.mean.mean.png)
![](plots/correlation/voronoi_avg_eigenvector_centrality-rotError.numSamples.std.png)
![](plots/correlation/topology_avg_betweenness_centrality-transError.mean.std.png)
![](plots/correlation/topology_avg_eigenvector_centrality-transError.std.mean.png)
![](plots/correlation/topology_avg_eigenvector_centrality-rotError.mean.std.png)
![](plots/correlation/topology_std_katz_centrality-rotError.std.mean.png)
![](plots/correlation/topology_nodes-transError.std.std.png)
![](plots/correlation/avgRoomPerimeter-rotError.std.std.png)
![](plots/correlation/voronoi_avg_eigenvector_centrality-transError.mean.mean.png)
![](plots/correlation/voronoi_nodes-rotError.std.mean.png)
![](plots/correlation/voronoi_diameter-transError.std.mean.png)
![](plots/correlation/topology_density-transError.mean.std.png)
![](plots/correlation/traversalTime-transError.std.mean.png)
![](plots/correlation/roomPerimeter-rotError.numSamples.mean.png)
![](plots/correlation/avgRoomWallRatio-rotError.numSamples.mean.png)
![](plots/correlation/topology_diameter-transError.std.mean.png)
![](plots/correlation/topology_std_katz_centrality-transError.std.mean.png)
![](plots/correlation/voronoi_std_katz_centrality-rotError.std.mean.png)
![](plots/correlation/wallRatio-rotError.std.std.png)
![](plots/correlation/topology_avg_closeness_centrality-transError.std.mean.png)
![](plots/correlation/numRooms-rotError.mean.std.png)
![](plots/correlation/topology_density-transError.mean.mean.png)
![](plots/correlation/avgRoomArea-rotError.mean.std.png)
![](plots/correlation/voronoi_std_eigenvector_centrality-transError.std.mean.png)
![](plots/correlation/perimeter-transError.std.mean.png)
![](plots/correlation/topology_avg_katz_centrality-transError.mean.mean.png)
![](plots/correlation/area-rotError.numSamples.mean.png)
![](plots/correlation/voronoi_density-rotError.mean.mean.png)
![](plots/correlation/voronoi_edges-rotError.std.mean.png)
![](plots/correlation/traversalTime-transError.numSamples.mean.png)
![](plots/correlation/topology_density-rotError.std.mean.png)
![](plots/correlation/topology_std_betweenness_centrality-transError.mean.std.png)
![](plots/correlation/roomPerimeter-transError.mean.std.png)
![](plots/correlation/voronoi_avg_betweenness_centrality-rotError.std.std.png)
![](plots/correlation/voronoi_diameter-transError.numSamples.mean.png)
![](plots/correlation/topology_diameter-transError.numSamples.std.png)
![](plots/correlation/voronoi_edges-rotError.numSamples.std.png)
![](plots/correlation/topology_avg_closeness_centrality-transError.numSamples.mean.png)
![](plots/correlation/wallRatio-rotError.std.mean.png)
![](plots/correlation/numRooms-transError.std.mean.png)
![](plots/correlation/voronoi_avg_eigenvector_centrality-rotError.mean.std.png)
![](plots/correlation/totalTime-rotError.std.std.png)
![](plots/correlation/voronoi_std_betweenness_centrality-rotError.std.std.png)
![](plots/correlation/voronoi_avg_eigenvector_centrality-transError.std.std.png)
![](plots/correlation/topology_std_closeness_centrality-transError.numSamples.mean.png)
![](plots/correlation/area-transError.mean.std.png)
![](plots/correlation/roomPerimeter-transError.numSamples.std.png)
![](plots/correlation/topology_avg_closeness_centrality-rotError.mean.std.png)
![](plots/correlation/avgRoomArea-transError.std.std.png)
![](plots/correlation/voronoi_avg_katz_centrality-transError.std.mean.png)
![](plots/correlation/topology_edges-rotError.mean.mean.png)
![](plots/correlation/voronoi_avg_shortest_path_length-rotError.numSamples.std.png)
![](plots/correlation/voronoi_radius-rotError.std.std.png)
![](plots/correlation/voronoi_std_eigenvector_centrality-transError.std.std.png)
![](plots/correlation/voronoi_avg_shortest_path_length-transError.mean.std.png)
![](plots/correlation/voronoi_avg_betweenness_centrality-rotError.mean.std.png)
![](plots/correlation/voronoi_radius-rotError.numSamples.std.png)
![](plots/correlation/voronoi_avg_betweenness_centrality-rotError.std.mean.png)
![](plots/correlation/totalTime-rotError.mean.mean.png)
![](plots/correlation/topology_nodes-rotError.mean.std.png)
![](plots/correlation/roomPerimeter-rotError.std.std.png)
![](plots/correlation/topology_density-rotError.mean.mean.png)
![](plots/correlation/totalLength-transError.numSamples.std.png)
![](plots/correlation/voronoi_radius-rotError.std.mean.png)
![](plots/correlation/voronoi_avg_betweenness_centrality-transError.mean.std.png)
![](plots/correlation/voronoi_std_katz_centrality-rotError.mean.mean.png)
![](plots/correlation/numRooms-transError.std.std.png)
![](plots/correlation/voronoi_edges-transError.std.mean.png)
![](plots/correlation/avgRoomArea-transError.mean.std.png)
![](plots/correlation/area-rotError.mean.std.png)
![](plots/correlation/voronoi_density-transError.numSamples.std.png)
![](plots/correlation/voronoi_density-rotError.mean.std.png)
![](plots/correlation/voronoi_std_eigenvector_centrality-rotError.std.std.png)
![](plots/correlation/area-rotError.mean.mean.png)
![](plots/correlation/voronoi_std_eigenvector_centrality-rotError.std.mean.png)
![](plots/correlation/topology_avg_closeness_centrality-rotError.std.mean.png)


## Results table
Here are all the <predictor, performance> pairs with their r^2 coefficient, average 5-fold cross validated RMSE and average 5-fold cross-validated r^2 ordered by decreasing value of their r^2 coefficient.  

| Predictor (x)                                   |  Performance (y)                         |  r^2              |  avg 5-fold RMSE |  avg 5-fold r^2   | 
|-------------------------------------|----------------------------|-------------------|------------------|-------------------| 
| totalTime                           | transError.std.mean        | 0.802311726847    | 0.0722881111587  | 0.769636952765    | 
| totalLength                         | transError.std.mean        | 0.779565543565    | 0.0755701473318  | 0.729303958675    | 
| totalTime                           | rotError.numSamples.mean   | 0.742601715536    | 1160.02949612    | 0.689090957363    | 
| totalTime                           | transError.numSamples.mean | 0.742601715536    | 1205.54965757    | 0.588377866731    | 
| totalLength                         | transError.mean.mean       | 0.733000264706    | 0.0767143491321  | 0.653679577507    | 
| totalTime                           | transError.mean.mean       | 0.726456164396    | 0.074236630421   | 0.619781147048    | 
| traversalTime                       | transError.mean.mean       | 0.725450945708    | 0.0772000725804  | 0.678017688247    | 
| traversalTime                       | transError.std.mean        | 0.717800864184    | 0.0858592654698  | 0.668841834688    | 
| totalLength                         | rotError.numSamples.mean   | 0.696597127016    | 1290.96685448    | 0.651241994859    | 
| totalLength                         | transError.numSamples.mean | 0.696597127016    | 1323.83757069    | 0.653477762459    | 
| traversalTime                       | rotError.numSamples.mean   | 0.627032956419    | 1376.28481759    | 0.627842227788    | 
| traversalTime                       | transError.numSamples.mean | 0.627032956419    | 1319.36011779    | 0.507623777955    | 
| totalTime                           | transError.std.std         | 0.597982276348    | 0.0563908094018  | 0.542276261667    | 
| traversalTime                       | transError.mean.std        | 0.556854593623    | 0.024568070397   | 0.490788074659    | 
| totalLength                         | transError.std.std         | 0.538378854018    | 0.0610494784445  | 0.0909298591431   | 
| totalTime                           | rotError.numSamples.std    | 0.497400872201    | 2576.18254587    | 0.191022924942    | 
| totalTime                           | transError.numSamples.std  | 0.497400872201    | 2434.73160598    | -0.372295648876   | 
| totalTime                           | transError.mean.std        | 0.490223538695    | 0.0260349757955  | 0.381107935467    | 
| totalLength                         | transError.mean.std        | 0.477552425173    | 0.0267502080765  | 0.404790774359    | 
| totalLength                         | rotError.numSamples.std    | 0.418156824433    | 2421.14189447    | -0.234434718122   | 
| totalLength                         | transError.numSamples.std  | 0.418156824433    | 2446.42132186    | 0.448120941072    | 
| traversalTime                       | transError.std.std         | 0.400668188573    | 0.0634432072585  | 0.279313014029    | 
| voronoi_edges                       | transError.std.mean        | 0.378996433515    | 0.132800704037   | 0.311354258007    | 
| voronoi_nodes                       | transError.std.mean        | 0.377141242027    | 0.131106355731   | 0.255026884224    | 
| numRooms                            | transError.mean.std        | 0.373236820477    | 0.028761889535   | 0.149353109679    | 
| numRooms                            | transError.std.mean        | 0.343144287666    | 0.134907641267   | 0.255178794449    | 
| voronoi_numBifurcationPoints        | transError.std.mean        | 0.337835930161    | 0.133476757509   | 0.262863681075    | 
| voronoi_edges                       | transError.mean.mean       | 0.319539271144    | 0.120648395093   | 0.139353037258    | 
| voronoi_nodes                       | transError.mean.mean       | 0.318239344287    | 0.119960408456   | 0.318004216414    | 
| numRooms                            | transError.mean.mean       | 0.317733143692    | 0.118845601399   | 0.200143446804    | 
| topology_nodes                      | transError.mean.std        | 0.309894637224    | 0.0297363170096  | 0.202008196024    | 
| voronoi_avg_shortest_path_length    | transError.std.mean        | 0.302072879932    | 0.134867222654   | 0.251724998127    | 
| voronoi_nodes                       | rotError.numSamples.mean   | 0.301924017312    | 1853.35317766    | 0.173983900557    | 
| voronoi_nodes                       | transError.numSamples.mean | 0.301924017312    | 1823.77278028    | 0.312686465744    | 
| topology_edges                      | transError.mean.std        | 0.297959403976    | 0.0318515859406  | 0.0540063174714   | 
| voronoi_nodes                       | transError.mean.std        | 0.297812363377    | 0.030736862346   | 0.14380710956     | 
| voronoi_avg_shortest_path_length    | transError.mean.mean       | 0.296726303808    | 0.125242958021   | 0.176911344099    | 
| voronoi_edges                       | rotError.numSamples.mean   | 0.296615153227    | 1920.82113148    | 0.144245497183    | 
| voronoi_edges                       | transError.numSamples.mean | 0.296615153227    | 1832.03113333    | 0.275980647968    | 
| voronoi_edges                       | transError.mean.std        | 0.29302465584     | 0.0304463751166  | -0.00778676231897 | 
| traversalTime                       | rotError.numSamples.std    | 0.29144470159     | 2670.71885348    | 0.144908542568    | 
| traversalTime                       | transError.numSamples.std  | 0.29144470159     | 2698.88103074    | -0.185155881246   | 
| voronoi_numBifurcationPoints        | transError.mean.mean       | 0.284814215117    | 0.126034314613   | 0.148282664017    | 
| numRooms                            | rotError.numSamples.mean   | 0.273995682261    | 1822.90607642    | 0.180065111365    | 
| numRooms                            | transError.numSamples.mean | 0.273995682261    | 1954.7760596     | -0.013678482865   | 
| topology_nodes                      | transError.mean.mean       | 0.269088008147    | 0.122797529691   | 0.19942059197     | 
| voronoi_numBifurcationPoints        | transError.mean.std        | 0.26483231244     | 0.0309670306134  | -0.17127783722    | 
| voronoi_radius                      | transError.mean.mean       | 0.263285722566    | 0.126477368441   | -0.095658132014   | 
| topology_std_eigenvector_centrality | transError.mean.mean       | 0.262639783556    | 0.128643190243   | 0.167828552003    | 
| voronoi_std_eigenvector_centrality  | transError.std.mean        | 0.260799039638    | 0.146894806768   | 0.142639443594    | 
| topology_std_betweenness_centrality | transError.mean.std        | 0.259391678816    | 0.0319723786043  | -0.668822780581   | 
| topology_std_eigenvector_centrality | transError.mean.std        | 0.25748820687     | 0.0302996024967  | 0.170327801616    | 
| voronoi_avg_shortest_path_length    | transError.mean.std        | 0.255449938727    | 0.031211788399   | 0.0794898318882   | 
| topology_nodes                      | transError.std.mean        | 0.251657266031    | 0.143734900467   | 0.0368242777642   | 
| voronoi_avg_betweenness_centrality  | transError.std.mean        | 0.250676939418    | 0.142417090447   | 0.219479996153    | 
| voronoi_std_eigenvector_centrality  | transError.mean.mean       | 0.249209958408    | 0.134351972779   | -0.125307114689   | 
| voronoi_std_eigenvector_centrality  | transError.mean.std        | 0.24499176506     | 0.034962736573   | 0.0351575176149   | 
| voronoi_std_katz_centrality         | transError.std.mean        | 0.24478937904     | 0.15845187197    | 0.0274682601538   | 
| voronoi_nodes                       | rotError.mean.mean         | 0.242420355807    | 0.00370156388744 | -0.129718346403   | 
| topology_edges                      | transError.mean.mean       | 0.242132777881    | 0.129377857381   | 0.0698271084754   | 
| voronoi_radius                      | transError.std.mean        | 0.241929132279    | 0.140861191955   | 0.0253728456709   | 
| voronoi_std_katz_centrality         | transError.mean.mean       | 0.237689866549    | 0.136897229234   | -0.430014209747   | 
| voronoi_diameter                    | transError.std.mean        | 0.235633689418    | 0.136736079238   | 0.172140986378    | 
| voronoi_std_katz_centrality         | transError.mean.std        | 0.234762849193    | 0.03368568479    | 0.0368798415528   | 
| voronoi_numBifurcationPoints        | rotError.numSamples.mean   | 0.234636661368    | 2031.06546952    | 0.0475853320048   | 
| voronoi_numBifurcationPoints        | transError.numSamples.mean | 0.234636661368    | 1924.92703416    | 0.122417602682    | 
| topology_avg_katz_centrality        | transError.mean.std        | 0.234582206506    | 0.0342788966337  | -0.139570234081   | 
| voronoi_avg_shortest_path_length    | rotError.numSamples.mean   | 0.233498590606    | 1935.34841561    | -0.234679900969   | 
| voronoi_avg_shortest_path_length    | transError.numSamples.mean | 0.233498590606    | 1928.23713317    | 0.212172954379    | 
| topology_std_eigenvector_centrality | transError.std.mean        | 0.232880018025    | 0.141422815431   | 0.0498010639789   | 
| voronoi_edges                       | rotError.mean.mean         | 0.232711702882    | 0.00348647456422 | 0.0247485304777   | 
| topology_edges                      | transError.std.mean        | 0.231752501905    | 0.14713522762    | 0.0684458217422   | 
| voronoi_numBifurcationPoints        | rotError.mean.mean         | 0.231139353675    | 0.00368467365163 | 0.0860280438306   | 
| voronoi_std_betweenness_centrality  | transError.mean.mean       | 0.230445064773    | 0.123531190585   | 0.180982552835    | 
| voronoi_radius                      | transError.mean.std        | 0.230157853576    | 0.0321680957265  | 0.0855238772507   | 
| voronoi_std_betweenness_centrality  | transError.std.mean        | 0.229929683941    | 0.13992192844    | 0.0257552237299   | 
| traversalTime                       | rotError.mean.mean         | 0.228793140401    | 0.00385110701261 | -0.0369194733642  | 
| voronoi_std_betweenness_centrality  | transError.mean.std        | 0.227807790846    | 0.0311177793196  | 0.102289125779    | 
| voronoi_diameter                    | transError.mean.mean       | 0.226797038722    | 0.131430170557   | -0.0190830429951  | 
| voronoi_avg_betweenness_centrality  | transError.mean.std        | 0.223823613044    | 0.0314346062679  | 0.128692117115    | 
| voronoi_avg_betweenness_centrality  | transError.mean.mean       | 0.222704898173    | 0.130498320713   | 0.180356560309    | 
| voronoi_nodes                       | rotError.std.mean          | 0.219209791365    | 0.00607710308896 | 0.103802957123    | 
| voronoi_edges                       | rotError.std.mean          | 0.21408651834     | 0.00543611693139 | 0.0619759616972   | 
| voronoi_diameter                    | transError.mean.std        | 0.211006988053    | 0.0321254348905  | 0.0856865699658   | 
| voronoi_std_closeness_centrality    | transError.mean.std        | 0.208776940154    | 0.0357937560646  | -0.235896827412   | 
| topology_std_betweenness_centrality | transError.mean.mean       | 0.208074630253    | 0.134969371843   | 0.0553718748724   | 
| voronoi_numBifurcationPoints        | rotError.std.mean          | 0.208065132781    | 0.00566708749427 | 0.126953484795    | 
| topology_avg_katz_centrality        | transError.mean.mean       | 0.20761227988     | 0.14406134408    | -0.394083793265   | 
| voronoi_std_closeness_centrality    | transError.mean.mean       | 0.206724447604    | 0.141455359853   | -0.234496488343   | 
| topology_avg_eigenvector_centrality | transError.mean.std        | 0.199597059734    | 0.0358982843681  | -0.29669081579    | 
| voronoi_std_eigenvector_centrality  | rotError.numSamples.mean   | 0.199242645885    | 2126.07902562    | -0.363612218432   | 
| voronoi_std_eigenvector_centrality  | transError.numSamples.mean | 0.199242645885    | 2120.51146022    | -0.119064985514   | 
| traversalTime                       | rotError.std.mean          | 0.198255379839    | 0.00637899262922 | -0.0551293545878  | 
| topology_avg_betweenness_centrality | transError.mean.std        | 0.192796825571    | 0.0336946806942  | 0.0244908937512   | 
| topology_numBifurcationPoints       | transError.mean.std        | 0.192524606044    | 0.0334243888374  | 0.100244521817    | 
| roomPerimeter                       | transError.std.mean        | 0.191877735295    | 0.148210415831   | 0.109663883627    | 
| voronoi_avg_betweenness_centrality  | rotError.numSamples.mean   | 0.18858868643     | 2023.53526522    | -0.172474949299   | 
| voronoi_avg_betweenness_centrality  | transError.numSamples.mean | 0.18858868643     | 1969.20738517    | 0.0949126378486   | 
| topology_nodes                      | rotError.numSamples.mean   | 0.188490978024    | 2141.03839114    | -1.00909043667    | 
| topology_nodes                      | transError.numSamples.mean | 0.188490978024    | 2006.02274911    | -0.0659405755316  | 
| voronoi_std_katz_centrality         | rotError.numSamples.mean   | 0.188039331689    | 2170.3870807     | 0.0491932907072   | 
| voronoi_std_katz_centrality         | transError.numSamples.mean | 0.188039331689    | 2094.39978571    | 0.0200484361213   | 
| numRooms                            | rotError.mean.mean         | 0.185706932063    | 0.00365294922458 | 0.139705421146    | 
| voronoi_std_closeness_centrality    | transError.std.mean        | 0.183078698814    | 0.152355216029   | -0.00400159155875 | 
| topology_std_eigenvector_centrality | rotError.numSamples.mean   | 0.182429182504    | 2072.93844288    | 0.131961408837    | 
| topology_std_eigenvector_centrality | transError.numSamples.mean | 0.182429182504    | 1963.66881       | 0.0155805023994   | 
| voronoi_avg_betweenness_centrality  | rotError.mean.mean         | 0.179591091176    | 0.00370056330081 | -0.019448330113   | 
| topology_std_betweenness_centrality | transError.std.mean        | 0.178014532372    | 0.154741680923   | 0.0065039718002   | 
| topology_edges                      | rotError.numSamples.mean   | 0.177564895039    | 2064.32821182    | -0.0556859487795  | 
| topology_edges                      | transError.numSamples.mean | 0.177564895039    | 2056.40554603    | -0.285594956338   | 
| topology_avg_katz_centrality        | transError.std.mean        | 0.177172798484    | 0.169920519961   | -0.133972680398   | 
| voronoi_nodes                       | transError.std.std         | 0.173472626762    | 0.0799104681108  | 0.167360263281    | 
| voronoi_edges                       | transError.std.std         | 0.17137996165     | 0.0792628418498  | 0.0226579841027   | 
| voronoi_std_eigenvector_centrality  | rotError.mean.mean         | 0.170817669331    | 0.00388035888562 | -0.573902352246   | 
| topology_avg_eigenvector_centrality | transError.mean.mean       | 0.170516883162    | 0.146160339863   | -0.14323564701    | 
| topology_avg_betweenness_centrality | transError.mean.mean       | 0.168844410642    | 0.138341781933   | -0.187984522164   | 
| roomPerimeter                       | transError.mean.mean       | 0.168831564359    | 0.130995611713   | 0.110842763481    | 
| voronoi_radius                      | rotError.numSamples.mean   | 0.168324826952    | 2029.03728293    | 0.169773246933    | 
| voronoi_radius                      | transError.numSamples.mean | 0.168324826952    | 1993.94322972    | 0.102977701357    | 
| voronoi_radius                      | rotError.mean.mean         | 0.167317379665    | 0.00381234841874 | 0.0744914643173   | 
| voronoi_avg_betweenness_centrality  | rotError.std.mean          | 0.167230742872    | 0.00615669857511 | -0.0686730783123  | 
| voronoi_std_katz_centrality         | rotError.mean.mean         | 0.163720221511    | 0.00384402988288 | 0.0608250965363   | 
| voronoi_diameter                    | rotError.numSamples.mean   | 0.162378529943    | 2071.01435063    | 0.0937597135595   | 
| voronoi_diameter                    | transError.numSamples.mean | 0.162378529943    | 2035.51815064    | 0.0465906420067   | 
| voronoi_avg_closeness_centrality    | transError.mean.mean       | 0.16224978202     | 0.140951950319   | -0.350403470958   | 
| voronoi_avg_closeness_centrality    | transError.mean.std        | 0.162035184754    | 0.0350565637433  | -0.111918290979   | 
| voronoi_avg_shortest_path_length    | rotError.mean.mean         | 0.158239447512    | 0.00404027112908 | 0.0377328022905   | 
| voronoi_avg_closeness_centrality    | transError.std.mean        | 0.157249242044    | 0.164236226367   | -0.152642050661   | 
| topology_nodes                      | rotError.mean.mean         | 0.154160941658    | 0.00384960122405 | -0.181652386424   | 
| topology_edges                      | rotError.mean.mean         | 0.152580511885    | 0.00371092937645 | 0.0492839742998   | 
| topology_avg_eigenvector_centrality | transError.std.mean        | 0.149417793332    | 0.168269362844   | -1.05933478246    | 
| numRooms                            | rotError.std.mean          | 0.145214223852    | 0.00540728444538 | 0.00616510589525  | 
| voronoi_avg_shortest_path_length    | transError.std.std         | 0.144464307607    | 0.0801707596247  | -0.320712560026   | 
| voronoi_avg_eigenvector_centrality  | transError.mean.std        | 0.144277435956    | 0.036184974758   | -0.625393379251   | 
| voronoi_std_closeness_centrality    | rotError.numSamples.mean   | 0.14381137516     | 2203.86371938    | 0.0378559372079   | 
| voronoi_std_closeness_centrality    | transError.numSamples.mean | 0.14381137516     | 2200.18525076    | -0.0178580760696  | 
| topology_numBifurcationPoints       | transError.std.mean        | 0.142480120582    | 0.154770981284   | 0.0379145842558   | 
| voronoi_std_closeness_centrality    | rotError.mean.mean         | 0.142288692032    | 0.00405066193395 | -0.187499679615   | 
| voronoi_std_betweenness_centrality  | rotError.mean.mean         | 0.142254446982    | 0.00395595843852 | -0.199716114085   | 
| voronoi_avg_eigenvector_centrality  | transError.mean.mean       | 0.141868349715    | 0.143909692665   | -0.142401726177   | 
| topology_edges                      | rotError.std.mean          | 0.138130581439    | 0.00523352102037 | -0.559249391222   | 
| voronoi_std_betweenness_centrality  | rotError.numSamples.mean   | 0.137958688683    | 2092.89691012    | 0.0634334213097   | 
| voronoi_std_betweenness_centrality  | transError.numSamples.mean | 0.137958688683    | 2073.3301955     | 0.0416824793606   | 
| voronoi_diameter                    | rotError.mean.mean         | 0.137514930521    | 0.00355888479738 | -0.339576778783   | 
| voronoi_std_eigenvector_centrality  | transError.std.std         | 0.137288865798    | 0.0818197376264  | -0.196808659096   | 
| voronoi_std_betweenness_centrality  | rotError.std.mean          | 0.136925410254    | 0.00589112278286 | -0.230370562008   | 
| voronoi_nodes                       | rotError.numSamples.std    | 0.133789323322    | 3155.05059425    | 0.0752857060313   | 
| voronoi_nodes                       | transError.numSamples.std  | 0.133789323322    | 2967.75364165    | -0.214263190617   | 
| voronoi_avg_betweenness_centrality  | transError.std.std         | 0.133708631826    | 0.0789449861436  | -0.0823929940094  | 
| topology_density                    | transError.mean.std        | 0.133504494241    | 0.0450530699185  | -1.38104067899    | 
| topology_nodes                      | rotError.std.mean          | 0.132382870718    | 0.00633341290607 | -0.622620279641   | 
| voronoi_avg_eigenvector_centrality  | transError.std.mean        | 0.131978057856    | 0.179369372034   | -0.283102511378   | 
| topology_avg_betweenness_centrality | transError.std.mean        | 0.130584518308    | 0.160045770462   | -0.162428215921   | 
| voronoi_std_eigenvector_centrality  | rotError.std.mean          | 0.129996058472    | 0.00585842723774 | -0.539535710725   | 
| voronoi_edges                       | rotError.numSamples.std    | 0.128549841904    | 2946.57381946    | -0.293595698945   | 
| voronoi_edges                       | transError.numSamples.std  | 0.128549841904    | 3133.12624295    | -0.790739489184   | 
| voronoi_std_katz_centrality         | transError.std.std         | 0.128112740069    | 0.0800844281865  | -0.0973477203186  | 
| topology_std_betweenness_centrality | rotError.numSamples.mean   | 0.1280629264      | 2093.57840961    | -0.0584445178026  | 
| topology_std_betweenness_centrality | transError.numSamples.mean | 0.1280629264      | 2146.5858735     | -0.0186249417167  | 
| traversalTime                       | rotError.mean.std          | 0.127690790593    | 0.011507004113   | -13.5241884512    | 
| voronoi_avg_closeness_centrality    | rotError.numSamples.mean   | 0.127013008166    | 2158.62003783    | -0.0680196895821  | 
| voronoi_avg_closeness_centrality    | transError.numSamples.mean | 0.127013008166    | 2129.05940333    | -0.817349116913   | 
| topology_avg_katz_centrality        | rotError.numSamples.mean   | 0.125219318834    | 2234.43335655    | -0.32005226123    | 
| topology_avg_katz_centrality        | transError.numSamples.mean | 0.125219318834    | 2303.26154145    | -0.874393224515   | 
| topology_std_eigenvector_centrality | rotError.std.mean          | 0.124781458713    | 0.00562634836035 | -0.270433197365   | 
| numRooms                            | transError.std.std         | 0.123995477068    | 0.0791698791979  | 0.0280630724058   | 
| topology_std_eigenvector_centrality | rotError.mean.mean         | 0.123782796242    | 0.00385689940651 | -0.138702477501   | 
| topology_numBifurcationPoints       | rotError.numSamples.mean   | 0.123627308733    | 2144.68754017    | -0.160086695875   | 
| topology_numBifurcationPoints       | transError.numSamples.mean | 0.123627308733    | 2154.33876409    | -0.128813811737   | 
| voronoi_std_katz_centrality         | rotError.std.mean          | 0.123349747959    | 0.00596899902617 | -0.473528928088   | 
| topology_numBifurcationPoints       | transError.mean.mean       | 0.122261708788    | 0.141695403104   | -0.149723168173   | 
| roomPerimeter                       | transError.mean.std        | 0.119573817307    | 0.0346689591683  | -0.00341481744104 | 
| topology_nodes                      | transError.std.std         | 0.119541190152    | 0.0791391467924  | 0.0490591403186   | 
| voronoi_numBifurcationPoints        | transError.std.std         | 0.118181962574    | 0.0803207652414  | 0.00391665133769  | 
| voronoi_radius                      | rotError.std.mean          | 0.115575850489    | 0.0063261982617  | 0.0421016880906   | 
| topology_density                    | transError.mean.mean       | 0.113576445217    | 0.173223326039   | -1.47315493397    | 
| traversalTime                       | rotError.std.std           | 0.112670237627    | 0.0232835085173  | -9.89864327482    | 
| topology_nodes                      | rotError.numSamples.std    | 0.110306978738    | 2977.58451145    | -0.0747386410558  | 
| topology_nodes                      | transError.numSamples.std  | 0.110306978738    | 3090.70923376    | -0.402644367655   | 
| topology_std_eigenvector_centrality | transError.std.std         | 0.11011353756     | 0.081268813367   | 0.0790795056726   | 
| voronoi_density                     | transError.mean.std        | 0.109549661098    | 0.0432113732558  | -1.59813161604    | 
| voronoi_avg_shortest_path_length    | rotError.numSamples.std    | 0.108768162446    | 3018.29720391    | -0.450281390015   | 
| voronoi_avg_shortest_path_length    | transError.numSamples.std  | 0.108768162446    | 2972.80925529    | -0.0400214698045  | 
| voronoi_avg_eigenvector_centrality  | rotError.numSamples.mean   | 0.108425474278    | 2332.97031926    | -1.14902562399    | 
| voronoi_avg_eigenvector_centrality  | transError.numSamples.mean | 0.108425474278    | 2363.42289116    | -0.0629189506042  | 
| numRooms                            | rotError.numSamples.std    | 0.10826204365     | 3195.72757361    | -0.069031896144   | 
| numRooms                            | transError.numSamples.std  | 0.10826204365     | 3013.59642756    | -0.106717881278   | 
| voronoi_avg_shortest_path_length    | rotError.std.mean          | 0.108097845118    | 0.0062127588984  | -0.0244188737229  | 
| voronoi_std_eigenvector_centrality  | rotError.numSamples.std    | 0.106375277528    | 3043.20335808    | -0.0194249460237  | 
| voronoi_std_eigenvector_centrality  | transError.numSamples.std  | 0.106375277528    | 3048.57256834    | -0.186165774062   | 
| topology_std_closeness_centrality   | transError.mean.std        | 0.10557099444     | 0.0352786693145  | -0.225760095635   | 
| topology_avg_eigenvector_centrality | rotError.numSamples.mean   | 0.102629841854    | 2181.72642308    | -0.164611267819   | 
| topology_avg_eigenvector_centrality | transError.numSamples.mean | 0.102629841854    | 2205.38257307    | -0.0408245432189  | 
| voronoi_avg_betweenness_centrality  | rotError.numSamples.std    | 0.101748289123    | 3104.08963744    | -0.106116231474   | 
| voronoi_avg_betweenness_centrality  | transError.numSamples.std  | 0.101748289123    | 3088.28272392    | -0.104190252654   | 
| topology_std_closeness_centrality   | transError.mean.mean       | 0.101115148759    | 0.138313177899   | -0.0164842583136  | 
| voronoi_avg_eigenvector_centrality  | rotError.mean.mean         | 0.10068548405     | 0.00438434133658 | -0.467836882577   | 
| voronoi_density                     | transError.mean.mean       | 0.100279599029    | 0.173181841175   | -1.47484031187    | 
| voronoi_std_katz_centrality         | rotError.numSamples.std    | 0.100272255217    | 3054.18064595    | -0.20009794732    | 
| voronoi_std_katz_centrality         | transError.numSamples.std  | 0.100272255217    | 3220.56640554    | -0.141080869057   | 
| voronoi_avg_closeness_centrality    | rotError.mean.mean         | 0.0994829526809   | 0.00426738486111 | -0.145624987531   | 
| topology_std_closeness_centrality   | transError.std.mean        | 0.0991991806798   | 0.154909190563   | -0.241374532358   | 
| topology_avg_betweenness_centrality | rotError.numSamples.mean   | 0.0985349526802   | 2213.77878728    | 0.0173890879381   | 
| topology_avg_betweenness_centrality | transError.numSamples.mean | 0.0985349526802   | 2134.93203726    | -0.357698451993   | 
| voronoi_density                     | transError.std.mean        | 0.0965523907201   | 0.186634656081   | -0.723539963015   | 
| topology_std_betweenness_centrality | rotError.mean.mean         | 0.0965321528993   | 0.00419236718108 | -0.171861143812   | 
| voronoi_std_closeness_centrality    | transError.std.std         | 0.0964081437317   | 0.0848764205029  | 0.0665803728606   | 
| topology_avg_katz_centrality        | rotError.mean.mean         | 0.0938020420042   | 0.00462810252717 | -1.04137336298    | 
| voronoi_diameter                    | rotError.std.mean          | 0.0933788355978   | 0.00618200392281 | -0.399823775744   | 
| topology_std_eigenvector_centrality | rotError.numSamples.std    | 0.0930383160997   | 3094.44119439    | -0.0501069634621  | 
| topology_std_eigenvector_centrality | transError.numSamples.std  | 0.0930383160997   | 3065.29169591    | -0.222340075374   | 
| topology_edges                      | rotError.numSamples.std    | 0.0927329426412   | 3005.37070058    | -1.06426444362    | 
| topology_edges                      | transError.numSamples.std  | 0.0927329426412   | 3124.19197178    | -0.174656028172   | 
| topology_edges                      | transError.std.std         | 0.092276538847    | 0.0822431109977  | -0.0102400053782  | 
| topology_density                    | transError.std.mean        | 0.089854556185    | 0.201788889021   | -1.85079219754    | 
| voronoi_density                     | rotError.mean.mean         | 0.0885389921884   | 0.0048184757467  | -2.27277899363    | 
| voronoi_nodes                       | rotError.std.std           | 0.087378112244    | 0.0206424023734  | -9.30731504384    | 
| voronoi_radius                      | transError.std.std         | 0.0866491068137   | 0.0811248307232  | -0.00292444478611 | 
| voronoi_std_closeness_centrality    | rotError.std.mean          | 0.0858337778657   | 0.00653185329488 | -0.0718532269915  | 
| perimeter                           | transError.std.mean        | 0.0847038058156   | 0.157594559532   | -0.085036060629   | 
| topology_avg_betweenness_centrality | rotError.mean.mean         | 0.0838889375791   | 0.00434776383663 | -0.459815299452   | 
| voronoi_edges                       | rotError.std.std           | 0.0838368423063   | 0.022013617403   | -4.22958094421    | 
| voronoi_nodes                       | rotError.mean.std          | 0.0838138887616   | 0.0116257118485  | -30.755849262     | 
| voronoi_std_betweenness_centrality  | transError.std.std         | 0.0833568649387   | 0.0812185126327  | 0.0311843770088   | 
| voronoi_std_closeness_centrality    | rotError.numSamples.std    | 0.0830998377309   | 3243.8819723     | -0.286557145026   | 
| voronoi_std_closeness_centrality    | transError.numSamples.std  | 0.0830998377309   | 3047.66193233    | 0.0481719922977   | 
| voronoi_density                     | rotError.numSamples.mean   | 0.0830146692607   | 2520.24676283    | -0.243052656944   | 
| voronoi_density                     | transError.numSamples.mean | 0.0830146692607   | 2445.37658621    | -1.05056005829    | 
| area                                | transError.std.mean        | 0.0827519769973   | 0.158684697802   | -0.189848253281   | 
| topology_avg_katz_centrality        | transError.std.std         | 0.0826820456324   | 0.0840071482408  | -0.342355243544   | 
| voronoi_diameter                    | transError.std.std         | 0.0826682950036   | 0.0836193022999  | 0.0227759485356   | 
| voronoi_avg_closeness_centrality    | transError.std.std         | 0.0823958349406   | 0.0881520683823  | 0.0645961673113   | 
| voronoi_numBifurcationPoints        | rotError.std.std           | 0.0812886815315   | 0.0223780268907  | -5.9240284283     | 
| topology_std_betweenness_centrality | transError.std.std         | 0.0805953331447   | 0.0819181774857  | -0.0446824448162  | 
| roomPerimeter                       | rotError.numSamples.mean   | 0.0804558463951   | 2140.45570339    | 0.0281456325538   | 
| roomPerimeter                       | transError.numSamples.mean | 0.0804558463951   | 2139.82279681    | -0.0178168810378  | 
| topology_avg_betweenness_centrality | rotError.std.mean          | 0.079215661661    | 0.00561417227778 | -1.20547018906    | 
| voronoi_edges                       | rotError.mean.std          | 0.0791108778635   | 0.0117120656797  | -13.9259045048    | 
| voronoi_numBifurcationPoints        | rotError.mean.std          | 0.0787503705643   | 0.0112853087078  | -13.598135014     | 
| topology_avg_eigenvector_centrality | rotError.mean.mean         | 0.0765379956287   | 0.004501073384   | -1.12223100227    | 
| topology_avg_katz_centrality        | rotError.numSamples.std    | 0.0748704976512   | 3223.61663956    | -0.365666963269   | 
| topology_avg_katz_centrality        | transError.numSamples.std  | 0.0748704976512   | 3345.45866042    | -0.132491843159   | 
| totalTime                           | rotError.std.mean          | 0.0740040609552   | 0.00674540483739 | 0.0198576335175   | 
| voronoi_numBifurcationPoints        | rotError.numSamples.std    | 0.0732647029524   | 3138.77026268    | -0.0205770889275  | 
| voronoi_numBifurcationPoints        | transError.numSamples.std  | 0.0732647029524   | 3110.11264968    | -0.0182127250644  | 
| topology_std_betweenness_centrality | rotError.std.mean          | 0.0724248397933   | 0.00616031048595 | -0.00409028361141 | 
| topology_avg_eigenvector_centrality | transError.std.std         | 0.0718140641662   | 0.0858644472053  | -0.351454523634   | 
| voronoi_radius                      | rotError.numSamples.std    | 0.0711675788486   | 2970.54153945    | -0.282064987938   | 
| voronoi_radius                      | transError.numSamples.std  | 0.0711675788486   | 3103.91533624    | -0.205932678356   | 
| topology_std_betweenness_centrality | rotError.numSamples.std    | 0.0708661907198   | 3014.52031576    | -0.371659046122   | 
| topology_std_betweenness_centrality | transError.numSamples.std  | 0.0708661907198   | 3091.86281923    | -0.132205186012   | 
| topology_avg_katz_centrality        | rotError.std.mean          | 0.0707498229091   | 0.00633655217374 | -2.09845221466    | 
| topology_numBifurcationPoints       | rotError.mean.mean         | 0.0701961410392   | 0.00378260401125 | -0.0325116638415  | 
| totalLength                         | rotError.std.mean          | 0.0698885728304   | 0.00644285407315 | -0.459997142868   | 
| voronoi_avg_eigenvector_centrality  | rotError.std.mean          | 0.06943540856     | 0.00647614193346 | -0.17123648114    | 
| voronoi_avg_closeness_centrality    | rotError.numSamples.std    | 0.0692131718358   | 3160.12573013    | -0.125905823467   | 
| voronoi_avg_closeness_centrality    | transError.numSamples.std  | 0.0692131718358   | 2989.10237411    | -0.16060855204    | 
| area                                | transError.mean.mean       | 0.068733162519    | 0.141516594011   | 0.0431101532346   | 
| voronoi_avg_eigenvector_centrality  | transError.std.std         | 0.0676295194785   | 0.0928809533891  | -0.298180607601   | 
| perimeter                           | transError.mean.mean       | 0.065352119032    | 0.137894675749   | -0.0320537157857  | 
| topology_std_closeness_centrality   | rotError.numSamples.mean   | 0.0647884046739   | 2114.63901541    | -0.323564371939   | 
| topology_std_closeness_centrality   | transError.numSamples.mean | 0.0647884046739   | 2119.5730548     | -0.253379861465   | 
| voronoi_radius                      | rotError.mean.std          | 0.0646846585843   | 0.0111323880637  | -18.5701933594    | 
| topology_numBifurcationPoints       | rotError.numSamples.std    | 0.0642383376041   | 3162.72022111    | -0.810487771337   | 
| topology_numBifurcationPoints       | transError.numSamples.std  | 0.0642383376041   | 3031.00161672    | -0.52091599644    | 
| topology_numBifurcationPoints       | transError.std.std         | 0.0635916590323   | 0.0841599096157  | -0.0895006697265  | 
| topology_density                    | rotError.numSamples.mean   | 0.0634704531258   | 2500.53566387    | -0.628655814347   | 
| topology_density                    | transError.numSamples.mean | 0.0634704531258   | 2734.95883839    | -0.864157967591   | 
| topology_radius                     | transError.mean.std        | 0.0633699420815   | 0.0359028170745  | -0.125447454194   | 
| topology_avg_eigenvector_centrality | rotError.numSamples.std    | 0.0630317536903   | 3468.51131859    | -0.162302287894   | 
| topology_avg_eigenvector_centrality | transError.numSamples.std  | 0.0630317536903   | 3292.68188286    | -0.704498673728   | 
| voronoi_density                     | rotError.std.mean          | 0.061511991977    | 0.00762207333826 | -0.217248235055   | 
| topology_diameter                   | transError.mean.std        | 0.0610043595103   | 0.0364015815015  | -0.204373944559   | 
| totalTime                           | rotError.mean.mean         | 0.0605868532801   | 0.00426559278758 | -0.547790501875   | 
| topology_avg_betweenness_centrality | rotError.numSamples.std    | 0.0605312109242   | 3125.20359215    | -0.101971298658   | 
| topology_avg_betweenness_centrality | transError.numSamples.std  | 0.0605312109242   | 3128.14789936    | 0.00237312723411  | 
| voronoi_avg_eigenvector_centrality  | rotError.numSamples.std    | 0.0598250939822   | 3343.40933081    | -0.124576303409   | 
| voronoi_avg_eigenvector_centrality  | transError.numSamples.std  | 0.0598250939822   | 3357.52117485    | -0.714682811983   | 
| topology_avg_betweenness_centrality | transError.std.std         | 0.0585987299205   | 0.0862644754583  | 0.0113027113328   | 
| voronoi_avg_closeness_centrality    | rotError.std.mean          | 0.0577699716336   | 0.00646622987046 | -0.0920412660222  | 
| topology_numBifurcationPoints       | rotError.std.mean          | 0.0567195852743   | 0.0062350080524  | -0.169118734684   | 
| topology_avg_closeness_centrality   | transError.mean.std        | 0.0557539162416   | 0.0355346438721  | -0.0820108152402  | 
| totalLength                         | rotError.mean.mean         | 0.0556334533911   | 0.0041350892014  | -0.129032722038   | 
| voronoi_density                     | transError.std.std         | 0.0546141017188   | 0.0866819911336  | -1.37574808545    | 
| voronoi_diameter                    | rotError.numSamples.std    | 0.0546096400893   | 3013.32498692    | -0.337208995077   | 
| voronoi_diameter                    | transError.numSamples.std  | 0.0546096400893   | 3137.82168508    | -0.204865474603   | 
| voronoi_std_betweenness_centrality  | rotError.numSamples.std    | 0.0544883242075   | 2853.72317399    | -0.442793464046   | 
| voronoi_std_betweenness_centrality  | transError.numSamples.std  | 0.0544883242075   | 3078.79268079    | -0.361945703881   | 
| voronoi_radius                      | rotError.std.std           | 0.0540989687189   | 0.0207942081575  | -2.78673355199    | 
| voronoi_avg_betweenness_centrality  | rotError.std.std           | 0.0525904085718   | 0.0207681710704  | -14.5286108036    | 
| topology_avg_eigenvector_centrality | rotError.std.mean          | 0.052207273683    | 0.00690077962453 | -0.620287705206   | 
| voronoi_avg_shortest_path_length    | rotError.mean.std          | 0.0521113018582   | 0.0109788056488  | -4.52191788991    | 
| topology_std_closeness_centrality   | transError.std.std         | 0.049552009792    | 0.0833287302063  | -0.75149973378    | 
| voronoi_density                     | rotError.numSamples.std    | 0.0493869247948   | 3201.29960369    | -3.08195059105    | 
| voronoi_density                     | transError.numSamples.std  | 0.0493869247948   | 3727.55322006    | 0.00980330093228  | 
| topology_density                    | transError.std.std         | 0.0487224369409   | 0.0996161027637  | -0.686003539444   | 
| topology_avg_closeness_centrality   | transError.std.mean        | 0.0483339579708   | 0.158034815914   | -0.0588727828302  | 
| avgRoomPerimeter                    | rotError.mean.mean         | 0.0481500819184   | 0.00408421881672 | -0.157111096635   | 
| voronoi_diameter                    | rotError.mean.std          | 0.0442933414848   | 0.0104112504844  | -6.28517775007    | 
| voronoi_avg_shortest_path_length    | rotError.std.std           | 0.044046807556    | 0.0214453736019  | -7.54298894532    | 
| topology_density                    | rotError.numSamples.std    | 0.0433003101726   | 3893.71168816    | -0.766048069268   | 
| topology_density                    | transError.numSamples.std  | 0.0433003101726   | 3046.22101116    | -1.22413822936    | 
| roomPerimeter                       | transError.std.std         | 0.0428810988149   | 0.0830941861625  | 0.00401642445359  | 
| avgRoomArea                         | transError.std.mean        | 0.0423768807842   | 0.161126503058   | -0.106818100552   | 
| topology_avg_closeness_centrality   | transError.mean.mean       | 0.0415288445522   | 0.14071223721    | -0.0955579018921  | 
| totalLength                         | rotError.mean.std          | 0.0410409573338   | 0.011118011988   | -6.5423432467     | 
| topology_avg_shortest_path_length   | transError.mean.std        | 0.0408294494842   | 0.0358185285804  | -0.02796247499    | 
| topology_radius                     | transError.std.mean        | 0.0406400095923   | 0.160148260371   | -0.17319259563    | 
| voronoi_std_betweenness_centrality  | rotError.std.std           | 0.0398752211975   | 0.0182340665485  | -4.99428391018    | 
| avgRoomArea                         | transError.mean.mean       | 0.038875131266    | 0.144933182924   | -0.150138980049   | 
| topology_density                    | rotError.mean.mean         | 0.0388025880274   | 0.00440335943974 | -0.667384845871   | 
| voronoi_std_eigenvector_centrality  | rotError.std.std           | 0.0379732585498   | 0.0201163861871  | -6.17780503504    | 
| topology_nodes                      | rotError.std.std           | 0.0379272909849   | 0.0186583885184  | -7.36477912093    | 
| voronoi_avg_betweenness_centrality  | rotError.mean.std          | 0.0378170254789   | 0.00989758012144 | -12.0590463483    | 
| voronoi_diameter                    | rotError.std.std           | 0.0369896847674   | 0.0179129631157  | -4.0960973659     | 
| avgRoomPerimeter                    | rotError.std.mean          | 0.0369716478016   | 0.00619225913203 | -0.33067127269    | 
| topology_std_closeness_centrality   | rotError.numSamples.std    | 0.036916320427    | 3247.69572298    | -0.0936446122814  | 
| topology_std_closeness_centrality   | transError.numSamples.std  | 0.036916320427    | 3088.78540625    | -0.362380424307   | 
| totalLength                         | rotError.std.std           | 0.036864360423    | 0.0210715945147  | -4.89621672956    | 
| wallRatio                           | rotError.numSamples.std    | 0.0359455784003   | 3249.11774396    | -0.283536228221   | 
| wallRatio                           | transError.numSamples.std  | 0.0359455784003   | 3163.62309373    | -0.62044436207    | 
| voronoi_std_katz_centrality         | rotError.std.std           | 0.0356517578268   | 0.0215752352632  | -2.19191344891    | 
| topology_std_eigenvector_centrality | rotError.std.std           | 0.0355840128137   | 0.0183758976759  | -4.50571194908    | 
| topology_avg_shortest_path_length   | transError.std.mean        | 0.0350369777102   | 0.161115428672   | -0.00695003923636 | 
| topology_diameter                   | transError.std.mean        | 0.034885961167    | 0.163798460218   | -0.137173694539   | 
| voronoi_std_eigenvector_centrality  | rotError.mean.std          | 0.0348265109276   | 0.0103138512255  | -2.84333678099    | 
| topology_edges                      | rotError.std.std           | 0.0346875439875   | 0.0184279929229  | -10.2300986279    | 
| topology_radius                     | transError.mean.mean       | 0.034465988795    | 0.142343765826   | -0.1235767137     | 
| voronoi_std_katz_centrality         | rotError.mean.std          | 0.0324265866818   | 0.0102336001876  | -5.2217191876     | 
| wallRatio                           | transError.std.std         | 0.0317512380446   | 0.087165820925   | -0.380605663033   | 
| topology_nodes                      | rotError.mean.std          | 0.0313022529806   | 0.0101627174056  | -6.23095495188    | 
| totalTime                           | rotError.std.std           | 0.0305396918915   | 0.0212772702318  | -4.53920291665    | 
| numRooms                            | rotError.std.std           | 0.0302583857053   | 0.0204464037831  | -2.3384913916     | 
| totalTime                           | rotError.mean.std          | 0.0299241168813   | 0.0100690549228  | -9.15599917181    | 
| topology_diameter                   | transError.mean.mean       | 0.0296892750676   | 0.143156537476   | -0.0561935803477  | 
| topology_avg_closeness_centrality   | rotError.numSamples.mean   | 0.0295451967963   | 2207.93068198    | -0.149085498565   | 
| topology_avg_closeness_centrality   | transError.numSamples.mean | 0.0295451967963   | 2224.21067943    | -0.00513613511404 | 
| voronoi_std_betweenness_centrality  | rotError.mean.std          | 0.0284546451187   | 0.00958468639601 | -2.68050529653    | 
| topology_avg_betweenness_centrality | rotError.std.std           | 0.0282278574656   | 0.0183000566721  | -7.22126739307    | 
| numRooms                            | rotError.mean.std          | 0.028025574299    | 0.0100450666239  | -5.85721976931    | 
| topology_avg_closeness_centrality   | transError.std.std         | 0.0273958965835   | 0.0860881111654  | -0.034280029358   | 
| voronoi_std_closeness_centrality    | rotError.mean.std          | 0.0272019507905   | 0.0105572519897  | -10.6612115092    | 
| perimeter                           | rotError.numSamples.mean   | 0.0267402268455   | 2251.06430731    | -0.122538357307   | 
| perimeter                           | transError.numSamples.mean | 0.0267402268455   | 2198.55678062    | -0.0331743042902  | 
| area                                | rotError.numSamples.mean   | 0.0262227079649   | 2259.73011092    | -0.59693141916    | 
| area                                | transError.numSamples.mean | 0.0262227079649   | 2199.11564894    | -0.182288508298   | 
| topology_avg_shortest_path_length   | transError.mean.mean       | 0.0255606701653   | 0.146780503846   | -0.00404102720929 | 
| avgRoomWallRatio                    | transError.std.mean        | 0.0250874574709   | 0.170540656283   | -0.0822592197898  | 
| topology_diameter                   | rotError.mean.mean         | 0.0249468864588   | 0.00411236650119 | -0.100474415047   | 
| topology_std_eigenvector_centrality | rotError.mean.std          | 0.0246437265865   | 0.00959215623378 | -4.46842015407    | 
| topology_edges                      | rotError.mean.std          | 0.0244537574526   | 0.00981394300877 | -4.57573447209    | 
| topology_std_closeness_centrality   | rotError.mean.mean         | 0.0242496509392   | 0.00386038795323 | -0.454124750802   | 
| perimeter                           | transError.mean.std        | 0.023931936304    | 0.0360909865419  | -0.166952186219   | 
| topology_density                    | rotError.std.mean          | 0.0231258380044   | 0.00800241156354 | -1.52602897136    | 
| voronoi_std_closeness_centrality    | rotError.std.std           | 0.0224672731921   | 0.0210171419797  | -2.56627129952    | 
| avgRoomArea                         | rotError.mean.mean         | 0.0221766831112   | 0.00447743727312 | -0.108322507926   | 
| topology_avg_katz_centrality        | rotError.std.std           | 0.0217498942082   | 0.0218747421079  | -1.92836840721    | 
| avgRoomArea                         | rotError.numSamples.mean   | 0.0215551566924   | 2208.37087058    | -0.284326752059   | 
| avgRoomArea                         | transError.numSamples.mean | 0.0215551566924   | 2355.92991687    | -0.302673446972   | 
| topology_std_katz_centrality        | rotError.std.std           | 0.0205446941322   | 0.0205467348688  | -2.60170530925    | 
| topology_avg_betweenness_centrality | rotError.mean.std          | 0.0203592929589   | 0.0102793350822  | -4.31395981255    | 
| topology_std_katz_centrality        | rotError.std.mean          | 0.0201481243117   | 0.00673974333862 | -0.611270495221   | 
| wallRatio                           | rotError.numSamples.mean   | 0.019826735956    | 2204.53736152    | -0.0234107596449  | 
| wallRatio                           | transError.numSamples.mean | 0.019826735956    | 2232.56862425    | -0.244121829204   | 
| voronoi_avg_closeness_centrality    | rotError.mean.std          | 0.0195177511839   | 0.0107045200105  | -3.36397909416    | 
| avgRoomPerimeter                    | rotError.std.std           | 0.0193464860785   | 0.0206032907341  | -3.88224675042    | 
| voronoi_avg_eigenvector_centrality  | rotError.std.std           | 0.01883480781     | 0.0224350440981  | -2.06446947441    | 
| voronoi_avg_eigenvector_centrality  | rotError.mean.std          | 0.0178482210515   | 0.0103377399531  | -11.9546021558    | 
| topology_avg_katz_centrality        | rotError.mean.std          | 0.0177061759652   | 0.0107206497396  | -17.5819894309    | 
| topology_radius                     | rotError.numSamples.mean   | 0.0177011424152   | 2274.63533768    | -0.233435777113   | 
| topology_radius                     | transError.numSamples.mean | 0.0177011424152   | 2206.59368972    | -0.127919907322   | 
| perimeter                           | transError.std.std         | 0.0176401708413   | 0.0847788329304  | -0.012708663405   | 
| topology_avg_closeness_centrality   | rotError.numSamples.std    | 0.0170536175761   | 3171.80722851    | -0.105765950158   | 
| topology_avg_closeness_centrality   | transError.numSamples.std  | 0.0170536175761   | 3237.1320305     | -0.0989286542657  | 
| topology_radius                     | rotError.mean.mean         | 0.0169978238469   | 0.0042879487826  | -0.398477523381   | 
| topology_std_betweenness_centrality | rotError.std.std           | 0.0168569864114   | 0.01833866549    | -6.21405379897    | 
| topology_avg_shortest_path_length   | rotError.numSamples.mean   | 0.0166739524407   | 2218.82055361    | -0.322323663755   | 
| topology_avg_shortest_path_length   | transError.numSamples.mean | 0.0166739524407   | 2210.47138589    | -0.0508213344497  | 
| avgRoomPerimeter                    | rotError.mean.std          | 0.0160788135942   | 0.00954820184956 | -9.4742404994     | 
| topology_avg_eigenvector_centrality | rotError.std.std           | 0.0151873498406   | 0.0216757066458  | -8.67962467547    | 
| avgRoomArea                         | rotError.std.mean          | 0.0150538625007   | 0.00670681300739 | -0.0501225666921  | 
| voronoi_avg_katz_centrality         | rotError.numSamples.std    | 0.0148587286642   | 3276.73954266    | -0.657498520386   | 
| voronoi_avg_katz_centrality         | transError.numSamples.std  | 0.0148587286642   | 3157.96662651    | -0.0737251758997  | 
| topology_std_betweenness_centrality | rotError.mean.std          | 0.0145061977005   | 0.00942415081534 | -6.90935178929    | 
| voronoi_density                     | rotError.std.std           | 0.0144980403197   | 0.0224581034323  | -18.9054762717    | 
| voronoi_avg_closeness_centrality    | rotError.std.std           | 0.0144976828598   | 0.0208027299256  | -4.62013273359    | 
| area                                | transError.mean.std        | 0.0144281938319   | 0.0359241105527  | -0.0556761454884  | 
| topology_avg_shortest_path_length   | transError.std.std         | 0.0139368976185   | 0.0877060858302  | -0.179442752048   | 
| voronoi_density                     | rotError.mean.std          | 0.0136589282063   | 0.0110167884049  | -16.5872263905    | 
| voronoi_avg_katz_centrality         | rotError.mean.mean         | 0.0132736191715   | 0.00404214674452 | -0.405507225375   | 
| topology_avg_eigenvector_centrality | rotError.mean.std          | 0.0131853335254   | 0.010203659417   | -2.59887493141    | 
| voronoi_avg_katz_centrality         | rotError.numSamples.mean   | 0.0131816750822   | 2220.61640136    | -0.422025425747   | 
| voronoi_avg_katz_centrality         | transError.numSamples.mean | 0.0131816750822   | 2214.00113893    | -0.0470925594467  | 
| area                                | transError.std.std         | 0.0131767616981   | 0.0852213492117  | -0.424062483418   | 
| avgRoomPerimeter                    | transError.std.mean        | 0.0129868520406   | 0.16775301079    | -0.0294698250484  | 
| topology_diameter                   | rotError.numSamples.mean   | 0.0125342547956   | 2296.99405822    | -0.326157408362   | 
| topology_diameter                   | transError.numSamples.mean | 0.0125342547956   | 2199.80579515    | -0.268061485879   | 
| avgRoomArea                         | transError.std.std         | 0.0124331569297   | 0.0870010020283  | -0.0332928973137  | 
| roomPerimeter                       | rotError.mean.mean         | 0.0113324521769   | 0.00414266211905 | -0.073477564376   | 
| wallRatio                           | transError.std.mean        | 0.0110615439903   | 0.161084793474   | -0.170594693711   | 
| topology_std_katz_centrality        | rotError.mean.std          | 0.0108154416988   | 0.00953418176686 | -2.85463268228    | 
| roomPerimeter                       | rotError.std.mean          | 0.0102268018816   | 0.00645930155012 | -0.106976196564   | 
| avgRoomPerimeter                    | transError.mean.mean       | 0.0102254038784   | 0.14684727631    | -0.118187169383   | 
| roomPerimeter                       | rotError.numSamples.std    | 0.0100697573699   | 3145.39248038    | -0.445825276963   | 
| roomPerimeter                       | transError.numSamples.std  | 0.0100697573699   | 3157.03599048    | 0.035504456373    | 
| topology_avg_closeness_centrality   | rotError.mean.mean         | 0.00962639650278  | 0.00410954070697 | -0.360023732244   | 
| wallRatio                           | rotError.std.mean          | 0.00910891186586  | 0.00654623074252 | -0.201208797713   | 
| topology_radius                     | transError.std.std         | 0.00894574658013  | 0.0853872561487  | -0.0646594897613  | 
| avgRoomWallRatio                    | transError.mean.mean       | 0.00857233681415  | 0.144822157289   | -0.341582285234   | 
| area                                | rotError.std.std           | 0.00838248892369  | 0.0198336440991  | -3.1967429578     | 
| avgRoomArea                         | rotError.std.std           | 0.00828068079458  | 0.0212423418606  | -3.48989094858    | 
| voronoi_avg_katz_centrality         | rotError.std.mean          | 0.00823140754288  | 0.00587991935345 | -0.227137137568   | 
| area                                | rotError.mean.mean         | 0.00797074521774  | 0.00416080915235 | -0.47363199219    | 
| wallRatio                           | transError.mean.std        | 0.00746927962312  | 0.0366695797362  | -0.0793835404218  | 
| voronoi_avg_katz_centrality         | transError.std.std         | 0.00712702805381  | 0.0866220596849  | -0.285402558949   | 
| voronoi_avg_katz_centrality         | transError.mean.std        | 0.00707400798533  | 0.0359924012451  | -0.18193308079    | 
| topology_density                    | rotError.mean.std          | 0.00703237440052  | 0.010873548891   | -14.3374167902    | 
| topology_std_katz_centrality        | rotError.mean.mean         | 0.00686445178191  | 0.00401867344082 | -0.311675878019   | 
| avgRoomArea                         | rotError.mean.std          | 0.00682822544809  | 0.00968856772096 | -2.8499000849     | 
| topology_density                    | rotError.std.std           | 0.00681024133513  | 0.0229219559909  | -4.95474026743    | 
| avgRoomWallRatio                    | rotError.numSamples.mean   | 0.00680845797824  | 2194.69519896    | -0.0288485333241  | 
| avgRoomWallRatio                    | transError.numSamples.mean | 0.00680845797824  | 2227.52753068    | -0.250972561801   | 
| voronoi_avg_katz_centrality         | transError.std.mean        | 0.00653918476625  | 0.163363807676   | -0.0793556841575  | 
| area                                | rotError.std.mean          | 0.00637647614059  | 0.00655333030433 | -0.631226912411   | 
| topology_std_closeness_centrality   | rotError.std.mean          | 0.00632543645871  | 0.00641522214005 | -0.0822991715337  | 
| topology_avg_shortest_path_length   | rotError.numSamples.std    | 0.00625865684736  | 3261.14994752    | -0.131842154482   | 
| topology_avg_shortest_path_length   | transError.numSamples.std  | 0.00625865684736  | 3183.05071378    | -0.168571914264   | 
| topology_std_katz_centrality        | transError.std.std         | 0.00619421947105  | 0.0841344536297  | -0.225892474325   | 
| area                                | rotError.mean.std          | 0.00599306457388  | 0.00968289681655 | -4.2520178019     | 
| topology_avg_shortest_path_length   | rotError.mean.mean         | 0.00563297974979  | 0.00407504908208 | -0.26338550478    | 
| topology_diameter                   | rotError.std.mean          | 0.0056106697016   | 0.00600908702779 | -0.294856591718   | 
| wallRatio                           | rotError.std.std           | 0.00552512507615  | 0.0196926273004  | -2.3314667564     | 
| topology_numBifurcationPoints       | rotError.std.std           | 0.00547490193379  | 0.0202053092244  | -4.05708133509    | 
| avgRoomPerimeter                    | rotError.numSamples.std    | 0.00535416625769  | 3158.36927827    | -0.211257150152   | 
| avgRoomPerimeter                    | transError.numSamples.std  | 0.00535416625769  | 3351.59301371    | -0.345067274508   | 
| avgRoomWallRatio                    | rotError.std.std           | 0.00520657427223  | 0.0197401493302  | -3.97890947215    | 
| topology_diameter                   | transError.std.std         | 0.00517149275695  | 0.0880322454093  | -0.11892250689    | 
| avgRoomWallRatio                    | rotError.mean.std          | 0.00501729396163  | 0.00911003644013 | -1.89442137701    | 
| avgRoomWallRatio                    | rotError.std.mean          | 0.00460648109996  | 0.00678718116716 | -0.143786158706   | 
| avgRoomWallRatio                    | rotError.mean.mean         | 0.00428939313947  | 0.00426761773954 | -0.289082870184   | 
| wallRatio                           | rotError.mean.std          | 0.00397863533717  | 0.00979353155588 | -4.07780910687    | 
| voronoi_avg_katz_centrality         | transError.mean.mean       | 0.00364119410969  | 0.14379908283    | -0.105732549556   | 
| perimeter                           | rotError.std.std           | 0.00354493498825  | 0.0200712018857  | -1.47111747506    | 
| wallRatio                           | transError.mean.mean       | 0.00340109091257  | 0.145938230454   | -0.127755467747   | 
| topology_avg_shortest_path_length   | rotError.std.std           | 0.0033415554825   | 0.0200961077712  | -3.51163582605    | 
| topology_numBifurcationPoints       | rotError.mean.std          | 0.00303515099175  | 0.0096202974946  | -2.02913042551    | 
| voronoi_avg_katz_centrality         | rotError.mean.std          | 0.00238397354524  | 0.00940188886214 | -3.77735894294    | 
| perimeter                           | rotError.mean.std          | 0.00216423918411  | 0.00938640633509 | -2.09478339735    | 
| topology_radius                     | rotError.std.mean          | 0.00192809480044  | 0.0065297166689  | -0.446934320015   | 
| avgRoomPerimeter                    | transError.mean.std        | 0.0016051808797   | 0.0352126910778  | -0.100942480775   | 
| perimeter                           | rotError.std.mean          | 0.00141422924466  | 0.00653820954249 | -1.48027197436    | 
| topology_std_katz_centrality        | rotError.numSamples.mean   | 0.00132810538761  | 2229.24268151    | -0.0824585131965  | 
| topology_std_katz_centrality        | transError.numSamples.mean | 0.00132810538761  | 2261.48037294    | -0.164939970403   | 
| topology_radius                     | rotError.numSamples.std    | 0.00132369813797  | 3175.27821165    | -0.169808332892   | 
| topology_radius                     | transError.numSamples.std  | 0.00132369813797  | 3280.65056922    | -0.0251420269868  | 
| topology_std_katz_centrality        | transError.std.mean        | 0.00127373574192  | 0.164332456751   | -0.129240117928   | 
| topology_std_katz_centrality        | rotError.numSamples.std    | 0.00125171213818  | 3249.79833641    | -0.165459252725   | 
| topology_std_katz_centrality        | transError.numSamples.std  | 0.00125171213818  | 3181.21919619    | -0.412669562058   | 
| topology_avg_shortest_path_length   | rotError.mean.std          | 0.00109109276934  | 0.00966101917495 | -2.60199171835    | 
| topology_radius                     | rotError.std.std           | 0.000981035674716 | 0.0195539440381  | -3.6897440267     | 
| perimeter                           | rotError.mean.mean         | 0.000962510716811 | 0.0042303105055  | -0.302211090273   | 
| voronoi_avg_katz_centrality         | rotError.std.std           | 0.000839922190305 | 0.0206089962622  | -2.33190918432    | 
| topology_avg_closeness_centrality   | rotError.std.std           | 0.000796686985093 | 0.0199918394884  | -1.79152121907    | 
| topology_std_katz_centrality        | transError.mean.mean       | 0.000726885244717 | 0.148650310294   | -0.106380086368   | 
| perimeter                           | rotError.numSamples.std    | 0.000623649747533 | 3202.82348306    | -0.827271505793   | 
| perimeter                           | transError.numSamples.std  | 0.000623649747533 | 3244.37180029    | -0.128520740269   | 
| avgRoomWallRatio                    | transError.std.std         | 0.000604126485798 | 0.0838173315368  | -0.105810242492   | 
| topology_avg_closeness_centrality   | rotError.std.mean          | 0.000566007432477 | 0.00648316930498 | -0.646440924652   | 
| topology_diameter                   | rotError.mean.std          | 0.000519026557935 | 0.00948186697877 | -2.4637495577     | 
| topology_std_katz_centrality        | transError.mean.std        | 0.000494044026534 | 0.0366996007057  | -0.343154840326   | 
| wallRatio                           | rotError.mean.mean         | 0.000470117297002 | 0.00400655465456 | -0.234656215253   | 
| avgRoomArea                         | rotError.numSamples.std    | 0.000321188853834 | 3191.13769469    | -0.37227475762    | 
| avgRoomArea                         | transError.numSamples.std  | 0.000321188853834 | 3216.77736869    | -0.29346540784    | 
| avgRoomPerimeter                    | rotError.numSamples.mean   | 0.000258572203444 | 2300.3932642     | -0.216479405819   | 
| avgRoomPerimeter                    | transError.numSamples.mean | 0.000258572203444 | 2275.67795199    | -0.13667193831    | 
| avgRoomPerimeter                    | transError.std.std         | 0.000250897092736 | 0.0886205920102  | -0.0914614954414  | 
| topology_diameter                   | rotError.numSamples.std    | 0.000221784707549 | 3218.35401763    | -0.436015423826   | 
| topology_diameter                   | transError.numSamples.std  | 0.000221784707549 | 2959.07778582    | -0.426363371788   | 
| avgRoomWallRatio                    | rotError.numSamples.std    | 0.000120646654458 | 3078.85841379    | -0.162089332578   | 
| avgRoomWallRatio                    | transError.numSamples.std  | 0.000120646654458 | 3050.53706776    | -0.169026932927   | 
| area                                | rotError.numSamples.std    | 0.000114581693609 | 3171.25774113    | -0.502528076434   | 
| area                                | transError.numSamples.std  | 0.000114581693609 | 3176.95342507    | -0.105888428403   | 
| topology_std_closeness_centrality   | rotError.mean.std          | 0.000110244212466 | 0.0095731053205  | -2.17216946282    | 
| avgRoomArea                         | transError.mean.std        | 7.48867683749e-05 | 0.0363889784505  | -0.136866425642   | 
| topology_radius                     | rotError.mean.std          | 2.81036664674e-05 | 0.0089766041024  | -3.23110993415    | 
| topology_avg_closeness_centrality   | rotError.mean.std          | 2.40001717423e-05 | 0.00936252590978 | -1.30099187746    | 
| roomPerimeter                       | rotError.std.std           | 2.04569693426e-05 | 0.0204490789551  | -2.38148452647    | 
| roomPerimeter                       | rotError.mean.std          | 1.55918345025e-05 | 0.00922260114226 | -4.02786988245    | 
| topology_avg_shortest_path_length   | rotError.std.mean          | 1.06399815413e-05 | 0.0064442523245  | -0.147803960862   | 
| avgRoomWallRatio                    | transError.mean.std        | 9.23459644653e-06 | 0.036050810873   | -0.253253893914   | 
| topology_diameter                   | rotError.std.std           | 4.90381519702e-06 | 0.0194297958017  | -3.18214250735    | 
| topology_std_closeness_centrality   | rotError.std.std           | 1.91126880611e-06 | 0.0198526723947  | -5.07979691891    | 
