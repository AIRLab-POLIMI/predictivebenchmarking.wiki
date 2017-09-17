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
In this phase, the tool performs an extremely basic and rough correlation between the extracted geometrical features of each dataset and its performance, trying to seek a linear law.  
For local features, an average over all the rooms is performed.  

Contrary to our previous implementation, geometrical features and performance metrics are now considered only "as is", meaning that no further function transformations are applied; for instance, the tool will no longer try to correlate <log(numRooms), transError.mean.mean>, but only <numRooms, transError.mean.mean>. This is a deliberate choice, motivated by two main reasons:  
- for a human, it's quite easy to instictively look for non-linear patterns; we can exploit this to perform a high-level visual inspection of the plots to choose the most promising ones  
- for a computer, it's better to employ more powerful methods to look for non-linearity; i.e. SVMs with non-linear kernels, Neural Networks, etc.  

For each pair <predictor, performance> we obtain a **Pearson correlation coefficient** and a **p-value** that expresses the likelihood of obtaining the observed behavior if the data is uncorrelated, i.e. the lower the p-value, the higher the likelihood of correlation. We also plot the points on a graph together with the regression line.  

## Status
With respect to our original assessment of the situation, we now have much more data to draw conclusions upon.  

At the moment, statistics are computed on a dataset of 1058 runs distributed over a dataset of 49 different buildings, none of which include furnitures to avoid drawing unreliable conclusions due to the mixed nature of the dataset. A separate evaluation of environments containing furnitures could be carried out later on. This amounts to about 22 runs per dataset.  

A manual inspection of the runs has shown that, with few exceptions, the performance is quite stable across different runs on the same environment. Though the variance is not constant, the majority of the datasets have a standard deviation of the mean transitional error among their runs that is under 0.15 meters, going as low as 0.05-0.1 meters, and a standard deviation of the mean rotational error under 0.002 radian (0.11 degrees). Given the gaussian distribution of the sample mean, this implies that we can estimate the true mean transational error with a confidence level of 95% and an error of +-0.05 meters using 30 runs per dataset (which is close to what we have now). Of course, if we could gather more runs per dataset we could have a more precise estimate, which could be beneficial given that we are dealing with very small numbers - but it's still rather significant as it is now.  

To the moment, we have explored only the possibility of linear correlation between pairs of variable, which leaves open the possibility of expanding to the non-linear realm and to multiple variables correlation, for instance using SVMs.   

A visual inspection of the plots has however already shown some interesting points:  

* the measures of diameter and radius on the topological graph don't show any recognizable correlation with any of the performance measures, not only from a linear point of view (which would be obvious, given that they are integer measures) but also visually (0.25 Pearson correlation coefficient + there is no visual pattern, they seem to be randomly distributed).  
* the average shortest path length on the topological graph also doesn't correlate with any of the performance measures, not only in terms of linearity (< 0.15 Pearson correlation coefficient) but also visually, as points are essentially distributed as clouds.   
* the measures of average katz and eigenvalues centrality on the topological graph show some signs of correlation, albeit not very significantly so, with the average of the mean transational error (about -0.5 Pearson correlation coefficient); in this case a feeble negative trend can be observed, so that to higher values of the average katz and eigenvector centrality correspond lower values of the error.   
* the above trend is much less evident considering the measures of average closeness and betweenness centrality instead, whose correlation plots w.r.t. the mean transational error appear as clouds of points; the Pearson correlation coefficient in this case is under 0.35 in absolute value. The standard deviation of the betweenness centrality shows some correlation with the average mean transational error though, having a Pearson correlation coefficient of -0.462.  
* the measure of density on the topological graph also shows some signs of correlation with the average of the mean transational errors, having a Pearson correlation coefficient of -0.549.  
* in terms of structure, the number of rooms shows some signs of correlation with the average of the mean transational errors, but not significantly so with a 0.44 Pearson correlation coefficient. The same holds for the number of nodes and edges of the topological graph, from which the number of rooms is computed.  
* the measures of global wall ratio and average room wall ratio also don't correlate with any performance measure.  
* the average room area and the average room perimeter show stronger signs of correlation with the average of the mean transational error, scoring a Pearson correlation coefficient of about 0.63. A visual inspection however reveals the true weakness of this correlation, as the points are distributed around a central axis with very strong variance and thus this general trend doesn't translate into a meaningful prediction mechanism.  
* the measures of area, total time and total length show quite strong signs of correlation both with the average of the mean transational errors and the average of the standard deviations of the transational error, with Pearson correlation coefficients in the range of 0.75-0.8. The correlation also appears visually quite strong, with points being more concentrated around the central axis.   
* finally, the measures of roomPerimeter (i.e. the sum of the perimeters of all the rooms identified by the topological graph) and global perimeter show the strongest correlation of all, both with the average of the mean transational errors and the average of the standard deviations of the transational error, with Pearson correlation coefficients in the range of 0.8-0.85. Among them, the perimeter correlates very well with the average of the mean transational errors also from a visual point of view, with points being quite compact around the central axis.  

It is important to highlight that these results remain quite stable even when changing the composition of the datasets. Several evaluations have been performed using random subsets of the overall 49 environments dataset and all show similar correlation levels, which suggest they represent a real phenomenon and are not the result of some particularly lucky (or unlucky) combination of datasets.  

It is also worth remarking that all simulations have been performed from scratch on the same computer with the same configuration and that plenty of hardware resources were assigned to each virtual machine to avoid introducing errors unrelated to the dataset complexity.  

## Results plots
Here are the plots of all the tested <predictor, performance> pairs in alphabetical order.  

![](plots/correlation/none-area-none-rotError.mean.mean.png)
![](plots/correlation/none-area-none-rotError.mean.std.png)
![](plots/correlation/none-area-none-rotError.numSamples.mean.png)
![](plots/correlation/none-area-none-rotError.numSamples.std.png)
![](plots/correlation/none-area-none-rotError.std.mean.png)
![](plots/correlation/none-area-none-rotError.std.std.png)
![](plots/correlation/none-area-none-transError.mean.mean.png)
![](plots/correlation/none-area-none-transError.mean.std.png)
![](plots/correlation/none-area-none-transError.numSamples.mean.png)
![](plots/correlation/none-area-none-transError.numSamples.std.png)
![](plots/correlation/none-area-none-transError.std.mean.png)
![](plots/correlation/none-area-none-transError.std.std.png)
![](plots/correlation/none-avg_betweenness_centrality-none-rotError.mean.mean.png)
![](plots/correlation/none-avg_betweenness_centrality-none-rotError.mean.std.png)
![](plots/correlation/none-avg_betweenness_centrality-none-rotError.numSamples.mean.png)
![](plots/correlation/none-avg_betweenness_centrality-none-rotError.numSamples.std.png)
![](plots/correlation/none-avg_betweenness_centrality-none-rotError.std.mean.png)
![](plots/correlation/none-avg_betweenness_centrality-none-rotError.std.std.png)
![](plots/correlation/none-avg_betweenness_centrality-none-transError.mean.mean.png)
![](plots/correlation/none-avg_betweenness_centrality-none-transError.mean.std.png)
![](plots/correlation/none-avg_betweenness_centrality-none-transError.numSamples.mean.png)
![](plots/correlation/none-avg_betweenness_centrality-none-transError.numSamples.std.png)
![](plots/correlation/none-avg_betweenness_centrality-none-transError.std.mean.png)
![](plots/correlation/none-avg_betweenness_centrality-none-transError.std.std.png)
![](plots/correlation/none-avg_closeness_centrality-none-rotError.mean.mean.png)
![](plots/correlation/none-avg_closeness_centrality-none-rotError.mean.std.png)
![](plots/correlation/none-avg_closeness_centrality-none-rotError.numSamples.mean.png)
![](plots/correlation/none-avg_closeness_centrality-none-rotError.numSamples.std.png)
![](plots/correlation/none-avg_closeness_centrality-none-rotError.std.mean.png)
![](plots/correlation/none-avg_closeness_centrality-none-rotError.std.std.png)
![](plots/correlation/none-avg_closeness_centrality-none-transError.mean.mean.png)
![](plots/correlation/none-avg_closeness_centrality-none-transError.mean.std.png)
![](plots/correlation/none-avg_closeness_centrality-none-transError.numSamples.mean.png)
![](plots/correlation/none-avg_closeness_centrality-none-transError.numSamples.std.png)
![](plots/correlation/none-avg_closeness_centrality-none-transError.std.mean.png)
![](plots/correlation/none-avg_closeness_centrality-none-transError.std.std.png)
![](plots/correlation/none-avg_eigenvector_centrality-none-rotError.mean.mean.png)
![](plots/correlation/none-avg_eigenvector_centrality-none-rotError.mean.std.png)
![](plots/correlation/none-avg_eigenvector_centrality-none-rotError.numSamples.mean.png)
![](plots/correlation/none-avg_eigenvector_centrality-none-rotError.numSamples.std.png)
![](plots/correlation/none-avg_eigenvector_centrality-none-rotError.std.mean.png)
![](plots/correlation/none-avg_eigenvector_centrality-none-rotError.std.std.png)
![](plots/correlation/none-avg_eigenvector_centrality-none-transError.mean.mean.png)
![](plots/correlation/none-avg_eigenvector_centrality-none-transError.mean.std.png)
![](plots/correlation/none-avg_eigenvector_centrality-none-transError.numSamples.mean.png)
![](plots/correlation/none-avg_eigenvector_centrality-none-transError.numSamples.std.png)
![](plots/correlation/none-avg_eigenvector_centrality-none-transError.std.mean.png)
![](plots/correlation/none-avg_eigenvector_centrality-none-transError.std.std.png)
![](plots/correlation/none-avg_katz_centrality-none-rotError.mean.mean.png)
![](plots/correlation/none-avg_katz_centrality-none-rotError.mean.std.png)
![](plots/correlation/none-avg_katz_centrality-none-rotError.numSamples.mean.png)
![](plots/correlation/none-avg_katz_centrality-none-rotError.numSamples.std.png)
![](plots/correlation/none-avg_katz_centrality-none-rotError.std.mean.png)
![](plots/correlation/none-avg_katz_centrality-none-rotError.std.std.png)
![](plots/correlation/none-avg_katz_centrality-none-transError.mean.mean.png)
![](plots/correlation/none-avg_katz_centrality-none-transError.mean.std.png)
![](plots/correlation/none-avg_katz_centrality-none-transError.numSamples.mean.png)
![](plots/correlation/none-avg_katz_centrality-none-transError.numSamples.std.png)
![](plots/correlation/none-avg_katz_centrality-none-transError.std.mean.png)
![](plots/correlation/none-avg_katz_centrality-none-transError.std.std.png)
![](plots/correlation/none-avgRoomArea-none-rotError.mean.mean.png)
![](plots/correlation/none-avgRoomArea-none-rotError.mean.std.png)
![](plots/correlation/none-avgRoomArea-none-rotError.numSamples.mean.png)
![](plots/correlation/none-avgRoomArea-none-rotError.numSamples.std.png)
![](plots/correlation/none-avgRoomArea-none-rotError.std.mean.png)
![](plots/correlation/none-avgRoomArea-none-rotError.std.std.png)
![](plots/correlation/none-avgRoomArea-none-transError.mean.mean.png)
![](plots/correlation/none-avgRoomArea-none-transError.mean.std.png)
![](plots/correlation/none-avgRoomArea-none-transError.numSamples.mean.png)
![](plots/correlation/none-avgRoomArea-none-transError.numSamples.std.png)
![](plots/correlation/none-avgRoomArea-none-transError.std.mean.png)
![](plots/correlation/none-avgRoomArea-none-transError.std.std.png)
![](plots/correlation/none-avgRoomPerimeter-none-rotError.mean.mean.png)
![](plots/correlation/none-avgRoomPerimeter-none-rotError.mean.std.png)
![](plots/correlation/none-avgRoomPerimeter-none-rotError.numSamples.mean.png)
![](plots/correlation/none-avgRoomPerimeter-none-rotError.numSamples.std.png)
![](plots/correlation/none-avgRoomPerimeter-none-rotError.std.mean.png)
![](plots/correlation/none-avgRoomPerimeter-none-rotError.std.std.png)
![](plots/correlation/none-avgRoomPerimeter-none-transError.mean.mean.png)
![](plots/correlation/none-avgRoomPerimeter-none-transError.mean.std.png)
![](plots/correlation/none-avgRoomPerimeter-none-transError.numSamples.mean.png)
![](plots/correlation/none-avgRoomPerimeter-none-transError.numSamples.std.png)
![](plots/correlation/none-avgRoomPerimeter-none-transError.std.mean.png)
![](plots/correlation/none-avgRoomPerimeter-none-transError.std.std.png)
![](plots/correlation/none-avgRoomWallRatio-none-rotError.mean.mean.png)
![](plots/correlation/none-avgRoomWallRatio-none-rotError.mean.std.png)
![](plots/correlation/none-avgRoomWallRatio-none-rotError.numSamples.mean.png)
![](plots/correlation/none-avgRoomWallRatio-none-rotError.numSamples.std.png)
![](plots/correlation/none-avgRoomWallRatio-none-rotError.std.mean.png)
![](plots/correlation/none-avgRoomWallRatio-none-rotError.std.std.png)
![](plots/correlation/none-avgRoomWallRatio-none-transError.mean.mean.png)
![](plots/correlation/none-avgRoomWallRatio-none-transError.mean.std.png)
![](plots/correlation/none-avgRoomWallRatio-none-transError.numSamples.mean.png)
![](plots/correlation/none-avgRoomWallRatio-none-transError.numSamples.std.png)
![](plots/correlation/none-avgRoomWallRatio-none-transError.std.mean.png)
![](plots/correlation/none-avgRoomWallRatio-none-transError.std.std.png)
![](plots/correlation/none-avg_shortest_path_length-none-rotError.mean.mean.png)
![](plots/correlation/none-avg_shortest_path_length-none-rotError.mean.std.png)
![](plots/correlation/none-avg_shortest_path_length-none-rotError.numSamples.mean.png)
![](plots/correlation/none-avg_shortest_path_length-none-rotError.numSamples.std.png)
![](plots/correlation/none-avg_shortest_path_length-none-rotError.std.mean.png)
![](plots/correlation/none-avg_shortest_path_length-none-rotError.std.std.png)
![](plots/correlation/none-avg_shortest_path_length-none-transError.mean.mean.png)
![](plots/correlation/none-avg_shortest_path_length-none-transError.mean.std.png)
![](plots/correlation/none-avg_shortest_path_length-none-transError.numSamples.mean.png)
![](plots/correlation/none-avg_shortest_path_length-none-transError.numSamples.std.png)
![](plots/correlation/none-avg_shortest_path_length-none-transError.std.mean.png)
![](plots/correlation/none-avg_shortest_path_length-none-transError.std.std.png)
![](plots/correlation/none-density-none-rotError.mean.mean.png)
![](plots/correlation/none-density-none-rotError.mean.std.png)
![](plots/correlation/none-density-none-rotError.numSamples.mean.png)
![](plots/correlation/none-density-none-rotError.numSamples.std.png)
![](plots/correlation/none-density-none-rotError.std.mean.png)
![](plots/correlation/none-density-none-rotError.std.std.png)
![](plots/correlation/none-density-none-transError.mean.mean.png)
![](plots/correlation/none-density-none-transError.mean.std.png)
![](plots/correlation/none-density-none-transError.numSamples.mean.png)
![](plots/correlation/none-density-none-transError.numSamples.std.png)
![](plots/correlation/none-density-none-transError.std.mean.png)
![](plots/correlation/none-density-none-transError.std.std.png)
![](plots/correlation/none-diameter-none-rotError.mean.mean.png)
![](plots/correlation/none-diameter-none-rotError.mean.std.png)
![](plots/correlation/none-diameter-none-rotError.numSamples.mean.png)
![](plots/correlation/none-diameter-none-rotError.numSamples.std.png)
![](plots/correlation/none-diameter-none-rotError.std.mean.png)
![](plots/correlation/none-diameter-none-rotError.std.std.png)
![](plots/correlation/none-diameter-none-transError.mean.mean.png)
![](plots/correlation/none-diameter-none-transError.mean.std.png)
![](plots/correlation/none-diameter-none-transError.numSamples.mean.png)
![](plots/correlation/none-diameter-none-transError.numSamples.std.png)
![](plots/correlation/none-diameter-none-transError.std.mean.png)
![](plots/correlation/none-diameter-none-transError.std.std.png)
![](plots/correlation/none-edges-none-rotError.mean.mean.png)
![](plots/correlation/none-edges-none-rotError.mean.std.png)
![](plots/correlation/none-edges-none-rotError.numSamples.mean.png)
![](plots/correlation/none-edges-none-rotError.numSamples.std.png)
![](plots/correlation/none-edges-none-rotError.std.mean.png)
![](plots/correlation/none-edges-none-rotError.std.std.png)
![](plots/correlation/none-edges-none-transError.mean.mean.png)
![](plots/correlation/none-edges-none-transError.mean.std.png)
![](plots/correlation/none-edges-none-transError.numSamples.mean.png)
![](plots/correlation/none-edges-none-transError.numSamples.std.png)
![](plots/correlation/none-edges-none-transError.std.mean.png)
![](plots/correlation/none-edges-none-transError.std.std.png)
![](plots/correlation/none-nodes-none-rotError.mean.mean.png)
![](plots/correlation/none-nodes-none-rotError.mean.std.png)
![](plots/correlation/none-nodes-none-rotError.numSamples.mean.png)
![](plots/correlation/none-nodes-none-rotError.numSamples.std.png)
![](plots/correlation/none-nodes-none-rotError.std.mean.png)
![](plots/correlation/none-nodes-none-rotError.std.std.png)
![](plots/correlation/none-nodes-none-transError.mean.mean.png)
![](plots/correlation/none-nodes-none-transError.mean.std.png)
![](plots/correlation/none-nodes-none-transError.numSamples.mean.png)
![](plots/correlation/none-nodes-none-transError.numSamples.std.png)
![](plots/correlation/none-nodes-none-transError.std.mean.png)
![](plots/correlation/none-nodes-none-transError.std.std.png)
![](plots/correlation/none-numRooms-none-rotError.mean.mean.png)
![](plots/correlation/none-numRooms-none-rotError.mean.std.png)
![](plots/correlation/none-numRooms-none-rotError.numSamples.mean.png)
![](plots/correlation/none-numRooms-none-rotError.numSamples.std.png)
![](plots/correlation/none-numRooms-none-rotError.std.mean.png)
![](plots/correlation/none-numRooms-none-rotError.std.std.png)
![](plots/correlation/none-numRooms-none-transError.mean.mean.png)
![](plots/correlation/none-numRooms-none-transError.mean.std.png)
![](plots/correlation/none-numRooms-none-transError.numSamples.mean.png)
![](plots/correlation/none-numRooms-none-transError.numSamples.std.png)
![](plots/correlation/none-numRooms-none-transError.std.mean.png)
![](plots/correlation/none-numRooms-none-transError.std.std.png)
![](plots/correlation/none-perimeter-none-rotError.mean.mean.png)
![](plots/correlation/none-perimeter-none-rotError.mean.std.png)
![](plots/correlation/none-perimeter-none-rotError.numSamples.mean.png)
![](plots/correlation/none-perimeter-none-rotError.numSamples.std.png)
![](plots/correlation/none-perimeter-none-rotError.std.mean.png)
![](plots/correlation/none-perimeter-none-rotError.std.std.png)
![](plots/correlation/none-perimeter-none-transError.mean.mean.png)
![](plots/correlation/none-perimeter-none-transError.mean.std.png)
![](plots/correlation/none-perimeter-none-transError.numSamples.mean.png)
![](plots/correlation/none-perimeter-none-transError.numSamples.std.png)
![](plots/correlation/none-perimeter-none-transError.std.mean.png)
![](plots/correlation/none-perimeter-none-transError.std.std.png)
![](plots/correlation/none-radius-none-rotError.mean.mean.png)
![](plots/correlation/none-radius-none-rotError.mean.std.png)
![](plots/correlation/none-radius-none-rotError.numSamples.mean.png)
![](plots/correlation/none-radius-none-rotError.numSamples.std.png)
![](plots/correlation/none-radius-none-rotError.std.mean.png)
![](plots/correlation/none-radius-none-rotError.std.std.png)
![](plots/correlation/none-radius-none-transError.mean.mean.png)
![](plots/correlation/none-radius-none-transError.mean.std.png)
![](plots/correlation/none-radius-none-transError.numSamples.mean.png)
![](plots/correlation/none-radius-none-transError.numSamples.std.png)
![](plots/correlation/none-radius-none-transError.std.mean.png)
![](plots/correlation/none-radius-none-transError.std.std.png)
![](plots/correlation/none-roomPerimeter-none-rotError.mean.mean.png)
![](plots/correlation/none-roomPerimeter-none-rotError.mean.std.png)
![](plots/correlation/none-roomPerimeter-none-rotError.numSamples.mean.png)
![](plots/correlation/none-roomPerimeter-none-rotError.numSamples.std.png)
![](plots/correlation/none-roomPerimeter-none-rotError.std.mean.png)
![](plots/correlation/none-roomPerimeter-none-rotError.std.std.png)
![](plots/correlation/none-roomPerimeter-none-transError.mean.mean.png)
![](plots/correlation/none-roomPerimeter-none-transError.mean.std.png)
![](plots/correlation/none-roomPerimeter-none-transError.numSamples.mean.png)
![](plots/correlation/none-roomPerimeter-none-transError.numSamples.std.png)
![](plots/correlation/none-roomPerimeter-none-transError.std.mean.png)
![](plots/correlation/none-roomPerimeter-none-transError.std.std.png)
![](plots/correlation/none-std_betweenness_centrality-none-rotError.mean.mean.png)
![](plots/correlation/none-std_betweenness_centrality-none-rotError.mean.std.png)
![](plots/correlation/none-std_betweenness_centrality-none-rotError.numSamples.mean.png)
![](plots/correlation/none-std_betweenness_centrality-none-rotError.numSamples.std.png)
![](plots/correlation/none-std_betweenness_centrality-none-rotError.std.mean.png)
![](plots/correlation/none-std_betweenness_centrality-none-rotError.std.std.png)
![](plots/correlation/none-std_betweenness_centrality-none-transError.mean.mean.png)
![](plots/correlation/none-std_betweenness_centrality-none-transError.mean.std.png)
![](plots/correlation/none-std_betweenness_centrality-none-transError.numSamples.mean.png)
![](plots/correlation/none-std_betweenness_centrality-none-transError.numSamples.std.png)
![](plots/correlation/none-std_betweenness_centrality-none-transError.std.mean.png)
![](plots/correlation/none-std_betweenness_centrality-none-transError.std.std.png)
![](plots/correlation/none-std_closeness_centrality-none-rotError.mean.mean.png)
![](plots/correlation/none-std_closeness_centrality-none-rotError.mean.std.png)
![](plots/correlation/none-std_closeness_centrality-none-rotError.numSamples.mean.png)
![](plots/correlation/none-std_closeness_centrality-none-rotError.numSamples.std.png)
![](plots/correlation/none-std_closeness_centrality-none-rotError.std.mean.png)
![](plots/correlation/none-std_closeness_centrality-none-rotError.std.std.png)
![](plots/correlation/none-std_closeness_centrality-none-transError.mean.mean.png)
![](plots/correlation/none-std_closeness_centrality-none-transError.mean.std.png)
![](plots/correlation/none-std_closeness_centrality-none-transError.numSamples.mean.png)
![](plots/correlation/none-std_closeness_centrality-none-transError.numSamples.std.png)
![](plots/correlation/none-std_closeness_centrality-none-transError.std.mean.png)
![](plots/correlation/none-std_closeness_centrality-none-transError.std.std.png)
![](plots/correlation/none-std_eigenvector_centrality-none-rotError.mean.mean.png)
![](plots/correlation/none-std_eigenvector_centrality-none-rotError.mean.std.png)
![](plots/correlation/none-std_eigenvector_centrality-none-rotError.numSamples.mean.png)
![](plots/correlation/none-std_eigenvector_centrality-none-rotError.numSamples.std.png)
![](plots/correlation/none-std_eigenvector_centrality-none-rotError.std.mean.png)
![](plots/correlation/none-std_eigenvector_centrality-none-rotError.std.std.png)
![](plots/correlation/none-std_eigenvector_centrality-none-transError.mean.mean.png)
![](plots/correlation/none-std_eigenvector_centrality-none-transError.mean.std.png)
![](plots/correlation/none-std_eigenvector_centrality-none-transError.numSamples.mean.png)
![](plots/correlation/none-std_eigenvector_centrality-none-transError.numSamples.std.png)
![](plots/correlation/none-std_eigenvector_centrality-none-transError.std.mean.png)
![](plots/correlation/none-std_eigenvector_centrality-none-transError.std.std.png)
![](plots/correlation/none-std_katz_centrality-none-rotError.mean.mean.png)
![](plots/correlation/none-std_katz_centrality-none-rotError.mean.std.png)
![](plots/correlation/none-std_katz_centrality-none-rotError.numSamples.mean.png)
![](plots/correlation/none-std_katz_centrality-none-rotError.numSamples.std.png)
![](plots/correlation/none-std_katz_centrality-none-rotError.std.mean.png)
![](plots/correlation/none-std_katz_centrality-none-rotError.std.std.png)
![](plots/correlation/none-std_katz_centrality-none-transError.mean.mean.png)
![](plots/correlation/none-std_katz_centrality-none-transError.mean.std.png)
![](plots/correlation/none-std_katz_centrality-none-transError.numSamples.mean.png)
![](plots/correlation/none-std_katz_centrality-none-transError.numSamples.std.png)
![](plots/correlation/none-std_katz_centrality-none-transError.std.mean.png)
![](plots/correlation/none-std_katz_centrality-none-transError.std.std.png)
![](plots/correlation/none-totalLength-none-rotError.mean.mean.png)
![](plots/correlation/none-totalLength-none-rotError.mean.std.png)
![](plots/correlation/none-totalLength-none-rotError.numSamples.mean.png)
![](plots/correlation/none-totalLength-none-rotError.numSamples.std.png)
![](plots/correlation/none-totalLength-none-rotError.std.mean.png)
![](plots/correlation/none-totalLength-none-rotError.std.std.png)
![](plots/correlation/none-totalLength-none-transError.mean.mean.png)
![](plots/correlation/none-totalLength-none-transError.mean.std.png)
![](plots/correlation/none-totalLength-none-transError.numSamples.mean.png)
![](plots/correlation/none-totalLength-none-transError.numSamples.std.png)
![](plots/correlation/none-totalLength-none-transError.std.mean.png)
![](plots/correlation/none-totalLength-none-transError.std.std.png)
![](plots/correlation/none-totalTime-none-rotError.mean.mean.png)
![](plots/correlation/none-totalTime-none-rotError.mean.std.png)
![](plots/correlation/none-totalTime-none-rotError.numSamples.mean.png)
![](plots/correlation/none-totalTime-none-rotError.numSamples.std.png)
![](plots/correlation/none-totalTime-none-rotError.std.mean.png)
![](plots/correlation/none-totalTime-none-rotError.std.std.png)
![](plots/correlation/none-totalTime-none-transError.mean.mean.png)
![](plots/correlation/none-totalTime-none-transError.mean.std.png)
![](plots/correlation/none-totalTime-none-transError.numSamples.mean.png)
![](plots/correlation/none-totalTime-none-transError.numSamples.std.png)
![](plots/correlation/none-totalTime-none-transError.std.mean.png)
![](plots/correlation/none-totalTime-none-transError.std.std.png)
![](plots/correlation/none-wallRatio-none-rotError.mean.mean.png)
![](plots/correlation/none-wallRatio-none-rotError.mean.std.png)
![](plots/correlation/none-wallRatio-none-rotError.numSamples.mean.png)
![](plots/correlation/none-wallRatio-none-rotError.numSamples.std.png)
![](plots/correlation/none-wallRatio-none-rotError.std.mean.png)
![](plots/correlation/none-wallRatio-none-rotError.std.std.png)
![](plots/correlation/none-wallRatio-none-transError.mean.mean.png)
![](plots/correlation/none-wallRatio-none-transError.mean.std.png)
![](plots/correlation/none-wallRatio-none-transError.numSamples.mean.png)
![](plots/correlation/none-wallRatio-none-transError.numSamples.std.png)
![](plots/correlation/none-wallRatio-none-transError.std.mean.png)
![](plots/correlation/none-wallRatio-none-transError.std.std.png)




## Results table
Here are all the <predictor, performance> pairs with their Pearson correlation coefficient and P-Value, ordered by decreasing absolute value of their Pearson correlation coefficient.  

| Predictor (x)              |  Performance (y)           |  Pearson          |  P-Value          | 
|----------------------------|----------------------------|-------------------|-------------------| 
| perimeter                  | transError.mean.mean       | 0.841582605794    | 5.51629754702e-12 | 
| perimeter                  | transError.std.mean        | 0.834580340822    | 1.19968337203e-11 | 
| roomPerimeter              | transError.mean.mean       | 0.818235990781    | 6.44527918426e-11 | 
| roomPerimeter              | transError.std.mean        | 0.816329557545    | 7.75643969442e-11 | 
| totalTime                  | transError.std.mean        | 0.807972717585    | 1.70441817728e-10 | 
| area                       | transError.std.mean        | 0.807825098407    | 1.72769146799e-10 | 
| area                       | transError.mean.mean       | 0.799963800473    | 3.49975214113e-10 | 
| totalLength                | transError.std.mean        | 0.784337953633    | 1.3034970935e-09  | 
| totalTime                  | transError.mean.mean       | 0.76182219101     | 7.24842626712e-09 | 
| area                       | rotError.numSamples.mean   | 0.747310321326    | 1.98963180041e-08 | 
| area                       | transError.numSamples.mean | 0.747310321326    | 1.98963180041e-08 | 
| perimeter                  | rotError.numSamples.mean   | 0.745888083758    | 2.1886145985e-08  | 
| perimeter                  | transError.numSamples.mean | 0.745888083758    | 2.1886145985e-08  | 
| totalLength                | transError.mean.mean       | 0.732455858143    | 5.22675448619e-08 | 
| roomPerimeter              | rotError.numSamples.mean   | 0.691679711423    | 5.50258294518e-07 | 
| roomPerimeter              | transError.numSamples.mean | 0.691679711423    | 5.50258294518e-07 | 
| totalTime                  | rotError.numSamples.mean   | 0.688511601747    | 6.50247900272e-07 | 
| totalTime                  | transError.numSamples.mean | 0.688511601747    | 6.50247900272e-07 | 
| totalLength                | rotError.numSamples.mean   | 0.676634878861    | 1.19413969321e-06 | 
| totalLength                | transError.numSamples.mean | 0.676634878861    | 1.19413969321e-06 | 
| avgRoomPerimeter           | transError.mean.mean       | 0.635457896296    | 8.05563410777e-06 | 
| avgRoomPerimeter           | transError.std.mean        | 0.626756207471    | 1.16427027566e-05 | 
| avgRoomArea                | transError.mean.mean       | 0.60716733909     | 2.56410839663e-05 | 
| avgRoomArea                | rotError.numSamples.mean   | 0.604108617869    | 2.88692772249e-05 | 
| avgRoomArea                | transError.numSamples.mean | 0.604108617869    | 2.88692772249e-05 | 
| avgRoomArea                | transError.std.mean        | 0.593652150382    | 4.29088231778e-05 | 
| avgRoomPerimeter           | rotError.numSamples.mean   | 0.58980420211     | 4.94752500625e-05 | 
| avgRoomPerimeter           | transError.numSamples.mean | 0.58980420211     | 4.94752500625e-05 | 
| density                    | transError.mean.mean       | -0.548596802957   | 0.00020428764995  | 
| density                    | transError.std.mean        | -0.518084717376   | 0.000521333038411 | 
| avg_katz_centrality        | transError.mean.mean       | -0.502565752958   | 0.000812480010911 | 
| avg_katz_centrality        | transError.std.mean        | -0.478874791225   | 0.00153820462914  | 
| avg_eigenvector_centrality | transError.mean.mean       | -0.463786020796   | 0.00225707691047  | 
| std_betweenness_centrality | transError.mean.mean       | -0.462158478639   | 0.00234998368344  | 
| numRooms                   | transError.mean.mean       | 0.439248554715    | 0.00406325374516  | 
| std_betweenness_centrality | transError.std.mean        | -0.438147648448   | 0.00416773077353  | 
| avg_eigenvector_centrality | transError.std.mean        | -0.436477636545   | 0.00433068497211  | 
| numRooms                   | transError.std.mean        | 0.424214391452    | 0.00570668844221  | 
| nodes                      | transError.mean.mean       | 0.420025155118    | 0.00625652924063  | 
| nodes                      | transError.std.mean        | 0.409679664963    | 0.00781446323462  | 
| std_eigenvector_centrality | transError.std.mean        | -0.390149022009   | 0.0116776512782   | 
| std_eigenvector_centrality | transError.mean.mean       | -0.384482684114   | 0.0130651863584   | 
| density                    | rotError.numSamples.mean   | -0.380996402554   | 0.0139866165591   | 
| density                    | transError.numSamples.mean | -0.380996402554   | 0.0139866165591   | 
| avgRoomWallRatio           | transError.std.mean        | 0.365455456812    | 0.0187930441084   | 
| edges                      | transError.mean.mean       | 0.364476682812    | 0.019137292518    | 
| std_eigenvector_centrality | transError.mean.std        | -0.362920718714   | 0.0196954404001   | 
| nodes                      | rotError.std.mean          | 0.362715790341    | 0.0197699589525   | 
| avg_betweenness_centrality | transError.mean.mean       | -0.358385219062   | 0.0214008761869   | 
| edges                      | transError.std.mean        | 0.357431237162    | 0.0217748842499   | 
| edges                      | rotError.std.mean          | 0.35603950784     | 0.0223303007148   | 
| density                    | rotError.mean.mean         | -0.354200070246   | 0.0230825017654   | 
| edges                      | transError.mean.std        | 0.352489171176    | 0.0238010005441   | 
| std_betweenness_centrality | rotError.std.mean          | -0.35094638284    | 0.0244647891587   | 
| nodes                      | transError.mean.std        | 0.346888015347    | 0.0262848524551   | 
| numRooms                   | rotError.std.mean          | 0.339047174297    | 0.0301200728357   | 
| numRooms                   | transError.mean.std        | 0.331529964894    | 0.0342197044506   | 
| avg_katz_centrality        | rotError.numSamples.mean   | -0.329055524514   | 0.0356654006272   | 
| avg_katz_centrality        | transError.numSamples.mean | -0.329055524514   | 0.0356654006272   | 
| avg_betweenness_centrality | transError.std.mean        | -0.323701973096   | 0.0389648429172   | 
| avg_katz_centrality        | rotError.std.mean          | -0.321935250517   | 0.0401068334218   | 
| std_betweenness_centrality | rotError.mean.mean         | -0.320168966102   | 0.041275658896    | 
| density                    | rotError.std.mean          | -0.320035943025   | 0.0413647965769   | 
| avgRoomWallRatio           | rotError.numSamples.mean   | 0.319694420469    | 0.041594365514    | 
| avgRoomWallRatio           | transError.numSamples.mean | 0.319694420469    | 0.041594365514    | 
| avgRoomWallRatio           | transError.mean.mean       | 0.318388612447    | 0.0424816955455   | 
| std_eigenvector_centrality | rotError.std.mean          | -0.309802771547   | 0.0487061486878   | 
| nodes                      | rotError.mean.mean         | 0.30863394514     | 0.0496076568017   | 
| std_closeness_centrality   | transError.std.mean        | -0.307443766931   | 0.0505394017683   | 
| std_closeness_centrality   | transError.mean.mean       | -0.304461135704   | 0.0529363705594   | 
| avg_katz_centrality        | rotError.mean.mean         | -0.294241339388   | 0.0618492248784   | 
| avg_eigenvector_centrality | transError.numSamples.mean | -0.293719218189   | 0.0623347744547   | 
| avg_eigenvector_centrality | rotError.numSamples.mean   | -0.293719218189   | 0.0623347744547   | 
| numRooms                   | rotError.mean.mean         | 0.292260200309    | 0.063707670883    | 
| numRooms                   | rotError.numSamples.mean   | 0.286389382211    | 0.0694761646246   | 
| numRooms                   | transError.numSamples.mean | 0.286389382211    | 0.0694761646246   | 
| std_betweenness_centrality | rotError.numSamples.mean   | -0.285756744598   | 0.0701216010184   | 
| std_betweenness_centrality | transError.numSamples.mean | -0.285756744598   | 0.0701216010184   | 
| avg_closeness_centrality   | transError.std.mean        | -0.281214532109   | 0.0748955908617   | 
| edges                      | rotError.mean.mean         | 0.279753931872    | 0.0764837439713   | 
| avg_eigenvector_centrality | rotError.std.mean          | -0.27964944306    | 0.0765983611264   | 
| std_eigenvector_centrality | transError.numSamples.mean | -0.277212688012   | 0.0793096707257   | 
| std_eigenvector_centrality | rotError.numSamples.mean   | -0.277212688012   | 0.0793096707257   | 
| avg_closeness_centrality   | transError.mean.mean       | -0.27287034018    | 0.0843265293953   | 
| std_eigenvector_centrality | rotError.mean.mean         | -0.270519654252   | 0.087143428048    | 
| density                    | transError.mean.std        | -0.270270854362   | 0.0874457916303   | 
| nodes                      | rotError.numSamples.mean   | 0.266651660728    | 0.0919367161305   | 
| nodes                      | transError.numSamples.mean | 0.266651660728    | 0.0919367161305   | 
| avg_eigenvector_centrality | rotError.mean.mean         | -0.264477893416   | 0.0947184022945   | 
| radius                     | transError.mean.mean       | 0.261625748584    | 0.0984659303071   | 
| std_betweenness_centrality | transError.mean.std        | -0.25939072669    | 0.101481282872    | 
| radius                     | transError.std.mean        | 0.251119722091    | 0.113257296621    | 
| avg_katz_centrality        | transError.mean.std        | -0.249873275339   | 0.11511810929     | 
| area                       | rotError.numSamples.std    | 0.246755749784    | 0.119873335604    | 
| area                       | transError.numSamples.std  | 0.246755749784    | 0.119873335604    | 
| roomPerimeter              | rotError.numSamples.std    | 0.246687604582    | 0.119978904545    | 
| roomPerimeter              | transError.numSamples.std  | 0.246687604582    | 0.119978904545    | 
| avg_betweenness_centrality | rotError.std.mean          | -0.244830411973   | 0.122883033257    | 
| roomPerimeter              | transError.mean.std        | 0.24447732907     | 0.123441073692    | 
| std_closeness_centrality   | rotError.mean.mean         | -0.243245521478   | 0.125402810344    | 
| perimeter                  | rotError.numSamples.std    | 0.23688229164     | 0.135910088194    | 
| perimeter                  | transError.numSamples.std  | 0.23688229164     | 0.135910088194    | 
| avgRoomPerimeter           | rotError.mean.mean         | -0.233644643812   | 0.14150055008     | 
| totalTime                  | rotError.numSamples.std    | 0.223447512086    | 0.160216489638    | 
| totalTime                  | transError.numSamples.std  | 0.223447512086    | 0.160216489638    | 
| avg_betweenness_centrality | rotError.numSamples.mean   | -0.221799803858   | 0.163401909934    | 
| avg_betweenness_centrality | transError.numSamples.mean | -0.221799803858   | 0.163401909934    | 
| avgRoomArea                | transError.std.std         | 0.219297529053    | 0.168326761601    | 
| avg_closeness_centrality   | rotError.mean.mean         | -0.218556190483   | 0.169806171792    | 
| wallRatio                  | rotError.mean.mean         | 0.216871130133    | 0.173203658574    | 
| totalLength                | rotError.numSamples.std    | 0.216807218017    | 0.173333474654    | 
| totalLength                | transError.numSamples.std  | 0.216807218017    | 0.173333474654    | 
| std_closeness_centrality   | rotError.numSamples.mean   | -0.213785425681   | 0.179551227705    | 
| std_closeness_centrality   | transError.numSamples.mean | -0.213785425681   | 0.179551227705    | 
| edges                      | rotError.numSamples.mean   | 0.213622465445    | 0.17989100887     | 
| edges                      | transError.numSamples.mean | 0.213622465445    | 0.17989100887     | 
| diameter                   | transError.mean.mean       | 0.21270237001     | 0.181818075812    | 
| roomPerimeter              | transError.std.std         | 0.209577055725    | 0.188473596157    | 
| perimeter                  | transError.std.std         | 0.207708970285    | 0.192533267943    | 
| radius                     | rotError.mean.mean         | 0.204108221549    | 0.20053173788     | 
| area                       | transError.std.std         | 0.200340550033    | 0.209147486212    | 
| diameter                   | transError.std.mean        | 0.198978004707    | 0.212325806552    | 
| std_closeness_centrality   | rotError.std.mean          | -0.197862700162   | 0.214952237253    | 
| std_eigenvector_centrality | transError.std.std         | -0.194019013668   | 0.22417578888     | 
| avg_closeness_centrality   | rotError.numSamples.mean   | -0.192743069479   | 0.227296838454    | 
| avg_closeness_centrality   | transError.numSamples.mean | -0.192743069479   | 0.227296838454    | 
| avg_shortest_path_length   | transError.std.mean        | 0.191069891394    | 0.231434471294    | 
| avgRoomArea                | rotError.numSamples.std    | 0.189914167434    | 0.234322318008    | 
| avgRoomArea                | transError.numSamples.std  | 0.189914167434    | 0.234322318008    | 
| perimeter                  | transError.mean.std        | 0.186976508092    | 0.241772830997    | 
| avgRoomPerimeter           | rotError.numSamples.std    | 0.186420261067    | 0.243201423056    | 
| avgRoomPerimeter           | transError.numSamples.std  | 0.186420261067    | 0.243201423056    | 
| radius                     | rotError.std.mean          | 0.186354621099    | 0.243370379398    | 
| avg_eigenvector_centrality | transError.mean.std        | -0.186047502452   | 0.244161951246    | 
| std_closeness_centrality   | transError.mean.std        | -0.183100541101   | 0.251845810648    | 
| totalTime                  | rotError.mean.std          | -0.181531360227   | 0.256002666511    | 
| avg_shortest_path_length   | transError.mean.mean       | 0.18108305697     | 0.257198611853    | 
| radius                     | rotError.numSamples.mean   | 0.178230156361    | 0.264896563241    | 
| radius                     | transError.numSamples.mean | 0.178230156361    | 0.264896563241    | 
| totalLength                | rotError.mean.std          | -0.177906869907   | 0.265778404324    | 
| avg_closeness_centrality   | rotError.std.mean          | -0.176626677254   | 0.269289493049    | 
| diameter                   | rotError.mean.mean         | 0.175866735397    | 0.271388130685    | 
| roomPerimeter              | rotError.std.mean          | 0.167520203194    | 0.295145157465    | 
| avg_betweenness_centrality | rotError.mean.mean         | -0.166593892251   | 0.297861793035    | 
| avg_betweenness_centrality | transError.mean.std        | -0.160699663461   | 0.315522846008    | 
| std_katz_centrality        | rotError.mean.mean         | -0.159408886988   | 0.319476840305    | 
| nodes                      | transError.std.std         | 0.158977997563    | 0.320803674522    | 
| avg_betweenness_centrality | rotError.mean.std          | 0.158800675977    | 0.321350702816    | 
| perimeter                  | rotError.mean.std          | -0.155859574329   | 0.330509122418    | 
| wallRatio                  | transError.mean.mean       | 0.154098878745    | 0.336068696797    | 
| avgRoomPerimeter           | rotError.std.mean          | -0.153660225939   | 0.33746273276     | 
| std_katz_centrality        | transError.std.mean        | -0.151792291283   | 0.343438914338    | 
| edges                      | transError.std.std         | 0.150946716226    | 0.346165429416    | 
| numRooms                   | transError.std.std         | 0.149085156372    | 0.352214465126    | 
| std_eigenvector_centrality | rotError.numSamples.std    | -0.148748094447   | 0.353316562321    | 
| std_eigenvector_centrality | transError.numSamples.std  | -0.148748094447   | 0.353316562321    | 
| radius                     | transError.mean.std        | 0.148490617973    | 0.354159847521    | 
| density                    | transError.std.std         | -0.148340795829   | 0.354651105831    | 
| avg_closeness_centrality   | transError.mean.std        | -0.147602337849   | 0.357078503873    | 
| totalLength                | rotError.std.std           | -0.147549314539   | 0.357253183725    | 
| avgRoomArea                | rotError.mean.mean         | -0.147295723838   | 0.358089327065    | 
| avgRoomPerimeter           | transError.std.std         | 0.145366085324    | 0.364490446915    | 
| avgRoomPerimeter           | rotError.mean.std          | -0.144760417337   | 0.366513686621    | 
| avg_betweenness_centrality | rotError.std.std           | 0.143250555673    | 0.371586613711    | 
| diameter                   | rotError.std.mean          | 0.141131359554    | 0.378776992571    | 
| area                       | rotError.mean.std          | -0.140600853128   | 0.380589779001    | 
| totalTime                  | rotError.std.std           | -0.137042155245   | 0.392882007254    | 
| avgRoomPerimeter           | rotError.std.std           | -0.134683045815   | 0.401156562366    | 
| totalLength                | rotError.mean.mean         | -0.132597330137   | 0.40855522282     | 
| std_katz_centrality        | transError.mean.std        | -0.128416924528   | 0.423617134394    | 
| std_katz_centrality        | transError.mean.mean       | -0.127304374026   | 0.427677570271    | 
| area                       | rotError.std.std           | -0.125381211591   | 0.434747565258    | 
| diameter                   | transError.mean.std        | 0.124431805976    | 0.438261563945    | 
| diameter                   | rotError.numSamples.mean   | 0.121306537902    | 0.449939156099    | 
| diameter                   | transError.numSamples.mean | 0.121306537902    | 0.449939156099    | 
| density                    | rotError.numSamples.std    | -0.121212162349   | 0.450294405976    | 
| density                    | transError.numSamples.std  | -0.121212162349   | 0.450294405976    | 
| roomPerimeter              | rotError.mean.std          | -0.12119625128    | 0.450354313702    | 
| wallRatio                  | rotError.numSamples.mean   | 0.119527116951    | 0.456662917373    | 
| wallRatio                  | transError.numSamples.mean | 0.119527116951    | 0.456662917373    | 
| std_katz_centrality        | rotError.mean.std          | -0.114110666739   | 0.47745963904     | 
| area                       | rotError.mean.mean         | -0.113046109456   | 0.481604769947    | 
| std_closeness_centrality   | transError.std.std         | -0.109421188353   | 0.495859288526    | 
| std_katz_centrality        | rotError.numSamples.mean   | -0.108095691299   | 0.501125103932    | 
| std_katz_centrality        | transError.numSamples.mean | -0.108095691299   | 0.501125103932    | 
| perimeter                  | rotError.std.std           | -0.107991616217   | 0.501539765891    | 
| avg_eigenvector_centrality | rotError.mean.std          | 0.107928375548    | 0.501791818262    | 
| area                       | transError.mean.std        | 0.106247629936    | 0.508514142096    | 
| totalTime                  | transError.std.std         | 0.10612437475     | 0.509008893651    | 
| avg_shortest_path_length   | rotError.numSamples.mean   | 0.105950128389    | 0.509708739187    | 
| avg_shortest_path_length   | transError.numSamples.mean | 0.105950128389    | 0.509708739187    | 
| std_katz_centrality        | transError.std.std         | -0.103739279331   | 0.51863025892     | 
| avg_shortest_path_length   | rotError.mean.mean         | 0.102648607151    | 0.523059862817    | 
| std_betweenness_centrality | transError.std.std         | -0.102244153393   | 0.524707221957    | 
| std_katz_centrality        | rotError.std.std           | -0.100440808405   | 0.532083262792    | 
| avgRoomWallRatio           | rotError.std.std           | -0.100286894471   | 0.532715130397    | 
| avgRoomWallRatio           | rotError.mean.mean         | -0.0991007087484  | 0.537597021939    | 
| totalLength                | transError.std.std         | 0.0979033326492   | 0.542546764447    | 
| avg_katz_centrality        | transError.std.std         | -0.0973674654805  | 0.544768992434    | 
| avgRoomWallRatio           | rotError.mean.std          | -0.0972770508209  | 0.545144367691    | 
| avgRoomArea                | rotError.std.std           | -0.0968535962459  | 0.546904067752    | 
| avgRoomArea                | rotError.std.mean          | -0.0948672341427  | 0.555194434323    | 
| avgRoomArea                | rotError.mean.std          | -0.0940839555086  | 0.558479697728    | 
| avg_closeness_centrality   | transError.std.std         | -0.091609353481   | 0.568918002932    | 
| avgRoomWallRatio           | rotError.numSamples.std    | 0.0883560923327   | 0.582775465437    | 
| avgRoomWallRatio           | transError.numSamples.std  | 0.0883560923327   | 0.582775465437    | 
| avg_katz_centrality        | rotError.mean.std          | 0.0874788820858   | 0.58653772414     | 
| std_closeness_centrality   | rotError.numSamples.std    | -0.086610792603   | 0.590271477496    | 
| std_closeness_centrality   | transError.numSamples.std  | -0.086610792603   | 0.590271477496    | 
| avgRoomWallRatio           | rotError.std.mean          | -0.0842614632172  | 0.600428553187    | 
| totalTime                  | transError.mean.std        | 0.0828323960256   | 0.60664385947     | 
| roomPerimeter              | rotError.std.std           | -0.0803586479828  | 0.617467421009    | 
| radius                     | transError.std.std         | 0.0796006164275   | 0.620800275448    | 
| numRooms                   | rotError.numSamples.std    | 0.0779003844004   | 0.628302904796    | 
| numRooms                   | transError.numSamples.std  | 0.0779003844004   | 0.628302904796    | 
| totalTime                  | rotError.mean.mean         | -0.0776660364337  | 0.629339936428    | 
| std_katz_centrality        | rotError.numSamples.std    | -0.0775142729665  | 0.630011891959    | 
| std_katz_centrality        | transError.numSamples.std  | -0.0775142729665  | 0.630011891959    | 
| std_katz_centrality        | rotError.std.mean          | -0.076952651528   | 0.632501111421    | 
| perimeter                  | rotError.std.mean          | 0.0732265882057   | 0.649116152904    | 
| avg_eigenvector_centrality | rotError.std.std           | 0.0729669741682   | 0.650280205467    | 
| wallRatio                  | transError.std.mean        | 0.0692005566683   | 0.667259089853    | 
| avg_shortest_path_length   | transError.mean.std        | 0.0685422833463   | 0.670243747328    | 
| avgRoomArea                | transError.mean.std        | 0.0673721346998   | 0.675561627005    | 
| nodes                      | rotError.numSamples.std    | 0.063472439684    | 0.693395630177    | 
| nodes                      | transError.numSamples.std  | 0.063472439684    | 0.693395630177    | 
| std_betweenness_centrality | rotError.mean.std          | 0.0615183194656   | 0.702394675366    | 
| diameter                   | transError.std.std         | 0.0610029736074   | 0.704774683451    | 
| avg_closeness_centrality   | rotError.numSamples.std    | -0.0596194250149  | 0.711177984439    | 
| avg_closeness_centrality   | transError.numSamples.std  | -0.0596194250149  | 0.711177984439    | 
| avg_shortest_path_length   | rotError.std.mean          | 0.0583795388518   | 0.716933091749    | 
| avg_katz_centrality        | rotError.std.std           | 0.0565997181128   | 0.725221379544    | 
| avg_eigenvector_centrality | transError.std.std         | -0.056294984014   | 0.726643605721    | 
| avg_katz_centrality        | rotError.numSamples.std    | -0.0537644786393  | 0.738488324369    | 
| avg_katz_centrality        | transError.numSamples.std  | -0.0537644786393  | 0.738488324369    | 
| totalTime                  | rotError.std.mean          | 0.0536372324168   | 0.739085539155    | 
| totalLength                | transError.mean.std        | 0.0513934629325   | 0.749640956471    | 
| avg_closeness_centrality   | rotError.std.std           | -0.0506433953783  | 0.75317969764     | 
| std_closeness_centrality   | rotError.std.std           | -0.0496217722892  | 0.758007623466    | 
| std_betweenness_centrality | rotError.std.std           | 0.0490218425022   | 0.760846981761    | 
| wallRatio                  | rotError.std.mean          | 0.0453053939023   | 0.778503965969    | 
| std_eigenvector_centrality | rotError.mean.std          | -0.0448828209799  | 0.780518783742    | 
| std_eigenvector_centrality | rotError.std.std           | -0.0435000629234  | 0.78712158236     | 
| wallRatio                  | transError.mean.std        | -0.0426085526513  | 0.79138646928     | 
| perimeter                  | rotError.mean.mean         | -0.0423698193328  | 0.79252956812     | 
| roomPerimeter              | rotError.mean.mean         | 0.0399947465149   | 0.803924828872    | 
| edges                      | rotError.numSamples.std    | 0.0372834556582   | 0.816982205609    | 
| edges                      | transError.numSamples.std  | 0.0372834556582   | 0.816982205609    | 
| std_closeness_centrality   | rotError.mean.std          | -0.0362268090261  | 0.822084392911    | 
| diameter                   | rotError.std.std           | 0.0358205464363   | 0.824048035038    | 
| wallRatio                  | rotError.numSamples.std    | 0.0356362856232   | 0.824938996685    | 
| wallRatio                  | transError.numSamples.std  | 0.0356362856232   | 0.824938996685    | 
| std_betweenness_centrality | rotError.numSamples.std    | -0.0348052909531  | 0.828959806904    | 
| std_betweenness_centrality | transError.numSamples.std  | -0.0348052909531  | 0.828959806904    | 
| avg_closeness_centrality   | rotError.mean.std          | -0.0332638976607  | 0.836429255478    | 
| wallRatio                  | rotError.mean.std          | 0.0332299539748   | 0.836593905531    | 
| wallRatio                  | rotError.std.std           | -0.0304961071567  | 0.849876928939    | 
| avg_shortest_path_length   | rotError.mean.std          | -0.0296805858453  | 0.853847442326    | 
| wallRatio                  | transError.std.std         | 0.0251620949186   | 0.875908443188    | 
| radius                     | rotError.std.std           | 0.024107235688    | 0.881072668588    | 
| density                    | rotError.mean.std          | 0.0240823130183   | 0.881194740986    | 
| numRooms                   | rotError.mean.std          | -0.0240218399253  | 0.881490952283    | 
| avg_shortest_path_length   | rotError.numSamples.std    | -0.0239254059391  | 0.881963341353    | 
| avg_shortest_path_length   | transError.numSamples.std  | -0.0239254059391  | 0.881963341353    | 
| avgRoomPerimeter           | transError.mean.std        | 0.0219418209105   | 0.89168880088     | 
| avg_shortest_path_length   | rotError.std.std           | -0.0211479198772  | 0.895585746767    | 
| radius                     | rotError.numSamples.std    | 0.0210208023852   | 0.896209943549    | 
| radius                     | transError.numSamples.std  | 0.0210208023852   | 0.896209943549    | 
| avg_betweenness_centrality | transError.std.std         | -0.0187901854412  | 0.907172865736    | 
| diameter                   | rotError.mean.std          | 0.0170892859486   | 0.915543903305    | 
| edges                      | rotError.std.std           | 0.0161531939215   | 0.92015481439     | 
| avg_eigenvector_centrality | rotError.numSamples.std    | -0.0156449479522  | 0.922659373548    | 
| avg_eigenvector_centrality | transError.numSamples.std  | -0.0156449479522  | 0.922659373548    | 
| nodes                      | rotError.std.std           | 0.0137024494082   | 0.932238298748    | 
| nodes                      | rotError.mean.std          | -0.0124764372291  | 0.938289001616    | 
| edges                      | rotError.mean.std          | -0.0121832797974  | 0.93973633323     | 
| area                       | rotError.std.mean          | -0.0119270779249  | 0.941001370373    | 
| avg_betweenness_centrality | rotError.numSamples.std    | 0.0114608251534   | 0.943303931871    | 
| avg_betweenness_centrality | transError.numSamples.std  | 0.0114608251534   | 0.943303931871    | 
| density                    | rotError.std.std           | 0.0105674936729   | 0.947716852391    | 
| avgRoomWallRatio           | transError.std.std         | 0.00816776565214  | 0.95957841309     | 
| radius                     | rotError.mean.std          | 0.00736958958966  | 0.963525730879    | 
| avgRoomWallRatio           | transError.mean.std        | 0.00631860156226  | 0.968724606238    | 
| totalLength                | rotError.std.mean          | -0.0046255719897  | 0.977102035566    | 
| numRooms                   | rotError.std.std           | -0.00229742747077 | 0.98862591669     | 
| avg_shortest_path_length   | transError.std.std         | 0.00190483992106  | 0.990569439669    | 
| diameter                   | rotError.numSamples.std    | -0.00110085593543 | 0.994549755648    | 
| diameter                   | transError.numSamples.std  | -0.00110085593543 | 0.994549755648    | 
