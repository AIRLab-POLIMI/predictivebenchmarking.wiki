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

### Correlation
In this phase, the tool performs an extremely basic and rough correlation between the extracted geometrical features of each dataset and its performance, trying to seek a linear law.  
For local features, an average over all the rooms is performed.  

Geometrical features and performance metrics are both considered "as is" and after a function transformation; for instance, the tool will not only try to correlate <numRooms, transError.mean.mean>, but also <log(numRooms), transError.mean.mean>, according to a series of specified candidate functions. This is done in an attempt to look for non-linear correlation while keeping a linear framework.  

For each pair <predictor, performance> we obtain a **Pearson correlation coefficient** and a **p-value** that expresses the likelihood of obtaining the observed behavior if the data is uncorrelated, i.e. the lower the p-value, the higher the likelihood of correlation. We also plot the points on a graph together with the regression line, but only if the Pearson correlation coefficient is **above a given threshold (0.65)**.

## Limitations and conclusions
There are two major limitations affecting this approach.  
First and foremost, we don't have enough data to derive "significant" conclusions, as we have performed the analysis on just about 20 datasets. In order to verify whether the trends that emerge from the plots are statistically significant, we need to gather and process more datasets. An interesting observation in this regard is that, judging from the limited variability of the performance results across the runs that we have performed, we can probably use a limited number of runs for each dataset and still get quite reliable performance measures. It's much more important at this point to actually test different datasets.  
Second, linear correlation is a pretty limited way to check for relationships between variables. In part because of its linearity, which however can be somewhat overcome by applying preprocessing functions to the desired variables (essentially changing the domain and co-domain), but also because it can only check correlation between two variables. In our context, it'd be interesting to investigate correlation among sets/vectors of variables, not just pairs. This, however, is heavily dependent on our ability to gather more data to analyse, otherwise the method is prone to overfitting.  

Having said this, there are still some interesting conclusions that can be drawn from the data.  
In particular, the Pearson correlation coefficients and the plots that we have obtained suggest the following:  
1. There doesn't seem to be significant correlation between aggregate measures of perimeter and area of the rooms and any of the metric evaluator statistics. The highest correlation we achieve here is for the pair <avgRoomPerimeter,log(rotError.numSamples.mean)>, which shows a Pearson correlation coefficient of	-0.416066042249 and a p-value of 0.0680541596136 (above the 0.05 significance level). Correlations with variables other than the number of samples show significantly lower Pearson coefficients, below 0.2.  
2. There is some correlation between global geometrical features of the environment and the metric evaluator statistics. The highest value is achieved by the pair <log(perimeter), transError.std.mean> with Pearson correlation coefficient 0.640387622797 and p-value 0.00235272195663. The area and wall ratio predictors don't seem to perform as well.  
3. Correlation between the average wall ratio and the average/standard deviation of the number of samples is more significant. The highest such example is for the pair <log(avgRoomWallRatio), rotError.numSamples.std> with a Pearson correlation coefficient of -0.685532156249 and a p-value of 0.000849396686882. Similar results hold for both the translational and the rotational error, but are limited to the number of samples and don't extend to other performance metrics.  This **could** suggest that environments with very narrow rooms and corridors have a more stable error that requires less relations to be computed precisely.  
4. Finally, the most interesting results are connected to the number of rooms. In this case, we have a quite strong correlation with the transational error mean, as shown by the pair <log(numRooms), log(transError.mean.mean)> with Pearson 0.776005219145 and p-value 5.7828261094e-05, but also without applying the log <numRooms, transError.mean.mean> with Pearson	0.714980362844 and p-value 0.000395633285651. Interestingly, this is true only for the translational error, with the rotational error being much less affected. This **could** suggest that environments with more rooms are more prone to errors than environments with very few rooms, which could make sense if the robot is continuously entering and exiting the rooms (as it complicates the path). It could be interesting to explore this relation and/or to consider related aspects, such as the structure of the topological graph of the environment.  


## Results plots
Here are the plots of the <predictor, performance> pairs that show a Pearson correlation coefficient greater than 0.65.  

#### x=log(numRooms),y=log(transError.mean.mean)
![x=log(numRooms),y=log(transError.mean.mean)](plots/correlation/log-numRooms-log-transError.mean.mean.png )

#### x=log(numRooms),y=log(transError.std.mean)  
![x=log(numRooms),y=log(transError.std.mean)](plots/correlation/log-numRooms-log-transError.std.mean.png)

#### x=log(numRooms),y=transError.mean.mean  
![x=log(numRooms),y=transError.mean.mean](plots/correlation/log-numRooms-none-transError.mean.mean.png)

#### x=log(numRooms),y=sqrt(transError.mean.mean)  
![x=log(numRooms),y=sqrt(transError.mean.mean)](plots/correlation/log-numRooms-sqrt-transError.mean.mean.png)

#### x=log(numRooms),y=sqrt(transError.std.mean)    
![x=log(numRooms),y=sqrt(transError.std.mean)](plots/correlation/log-numRooms-sqrt-transError.std.mean.png)

#### x=numRooms,y=log(transError.mean.mean)  
![x=numRooms,y=log(transError.mean.mean)](plots/correlation/none-numRooms-log-transError.mean.mean.png)

#### x=numRooms,y=log(transError.std.mean)  
![x=numRooms,y=log(transError.std.mean)](plots/correlation/none-numRooms-log-transError.std.mean.png)

#### x=numRooms,y=transError.mean.mean  
![x=numRooms,y=transError.mean.mean](plots/correlation/none-numRooms-none-transError.mean.mean.png)

#### x=numRooms,y=transError.std.mean  
![x=numRooms,y=transError.std.mean](plots/correlation/none-numRooms-none-transError.std.mean.png)

#### x=numRooms,y=sqrt(transError.mean.mean)  
![x=numRooms,y=sqrt(transError.mean.mean)](plots/correlation/none-numRooms-sqrt-transError.mean.mean.png)

#### x=numRooms,y=sqrt(transError.std.mean)  
![x=numRooms,y=sqrt(transError.std.mean)](plots/correlation/none-numRooms-sqrt-transError.std.mean.png)

#### x=sqrt(numRooms),y=log(transError.mean.mean)  
![x=sqrt(numRooms),y=log(transError.mean.mean)](plots/correlation/sqrt-numRooms-log-transError.mean.mean.png)

#### x=sqrt(numRooms),y=log(transError.std.mean)  
![x=sqrt(numRooms),y=log(transError.std.mean)](plots/correlation/sqrt-numRooms-log-transError.std.mean.png)

#### x=sqrt(numRooms),y=transError.mean.mean  
![x=sqrt(numRooms),y=transError.mean.mean](plots/correlation/sqrt-numRooms-none-transError.mean.mean.png)

#### x=sqrt(numRooms),y=transError.std.mean  
![x=sqrt(numRooms),y=transError.std.mean](plots/correlation/sqrt-numRooms-none-transError.std.mean.png)

#### x=sqrt(numRooms),y=sqrt(transError.mean.mean)  
[x=sqrt(numRooms),y=sqrt(transError.mean.mean)](plots/correlation/sqrt-numRooms-sqrt-transError.mean.mean.png)

#### x=sqrt(numRooms),y=sqrt(transError.std.mean)  
![x=sqrt(numRooms),y=sqrt(transError.std.mean)](plots/correlation/sqrt-numRooms-sqrt-transError.std.mean.png)

#### x=log(avgRoomWallRatio),y=rotError.numSamples.mean  
![x=log(avgRoomWallRatio),y=rotError.numSamples.mean](plots/correlation/log-avgRoomWallRatio-none-rotError.numSamples.mean.png)

#### x=log(avgRoomWallRatio),y=rotError.numSamples.std  
![x=log(avgRoomWallRatio),y=rotError.numSamples.std](plots/correlation/log-avgRoomWallRatio-none-rotError.numSamples.std.png)

#### x=log(avgRoomWallRatio),y=transError.numSamples.mean  
![x=log(avgRoomWallRatio),y=transError.numSamples.mean](plots/correlation/log-avgRoomWallRatio-none-transError.numSamples.mean.png)

#### x=log(avgRoomWallRatio),y=transError.numSamples.std  
![x=log(avgRoomWallRatio),y=transError.numSamples.std](plots/correlation/log-avgRoomWallRatio-none-transError.numSamples.std.png)

#### x=log(avgRoomWallRatio),y=sqrt(rootError.numSamples.mean)  
![x=log(avgRoomWallRatio),y=sqrt(rootError.numSamples.mean)](plots/correlation/log-avgRoomWallRatio-sqrt-rotError.numSamples.mean.png)

#### x=log(avgRoomWallRatio),y=sqrt(rotError.numSamples.std)  
![x=log(avgRoomWallRatio),y=sqrt(rotError.numSamples.std)](plots/correlation/log-avgRoomWallRatio-sqrt-rotError.numSamples.std.png)

#### x=log(avgRoomWallRatio),y=sqrt(transError.numSamples.mean)  
![x=log(avgRoomWallRatio),y=sqrt(transError.numSamples.mean)](plots/correlation/log-avgRoomWallRatio-sqrt-transError.numSamples.mean.png)

#### x=log(avgRoomWallRatio),y=sqrt(transError.numSamples.std)  
![x=log(avgRoomWallRatio),y=sqrt(transError.numSamples.std)](plots/correlation/log-avgRoomWallRatio-sqrt-transError.numSamples.std.png)


## Results table
Here are all the <predictor, performance> pairs with their Pearson correlation coefficient and P-Value, ordered by decreasing absolute value of their Pearson correlation coefficient.  

| x                      |  y                               |  Pearson          |  P-Value          | 
|------------------------|----------------------------------|-------------------|-------------------| 
| log(numRooms)          | log(transError.mean.mean)        | 0.776005219145    | 5.7828261094e-05  | 
| sqrt(numRooms)         | log(transError.mean.mean)        | 0.761724146698    | 9.52882753649e-05 | 
| log(numRooms)          | sqrt(transError.mean.mean)       | 0.748592190554    | 0.000146518998367 | 
| sqrt(numRooms)         | sqrt(transError.mean.mean)       | 0.74345651836     | 0.000172173824463 | 
| numRooms               | log(transError.mean.mean)        | 0.741069941472    | 0.000185347397893 | 
| numRooms               | sqrt(transError.mean.mean)       | 0.731971203914    | 0.000243793879575 | 
| sqrt(numRooms)         | transError.mean.mean             | 0.717556832949    | 0.000368433330011 | 
| numRooms               | transError.mean.mean             | 0.714980362844    | 0.000395633285651 | 
| log(numRooms)          | transError.mean.mean             | 0.713984241898    | 0.000406597964255 | 
| log(numRooms)          | log(transError.std.mean)         | 0.703079751772    | 0.000544563529781 | 
| log(numRooms)          | sqrt(transError.std.mean)        | 0.696457812307    | 0.000646330664934 | 
| sqrt(numRooms)         | log(transError.std.mean)         | 0.689928271506    | 0.00076201844618  | 
| sqrt(numRooms)         | sqrt(transError.std.mean)        | 0.686276373762    | 0.000834036005656 | 
| log(avgRoomWallRatio)  | rotError.numSamples.std          | -0.685532156249   | 0.000849396686882 | 
| log(avgRoomWallRatio)  | transError.numSamples.std        | -0.685532156249   | 0.000849396686882 | 
| log(numRooms)          | transError.std.mean              | 0.682378529944    | 0.000917168813556 | 
| log(avgRoomWallRatio)  | rotError.numSamples.mean         | -0.676165108788   | 0.00106411942756  | 
| log(avgRoomWallRatio)  | transError.numSamples.mean       | -0.676165108788   | 0.00106411942756  | 
| sqrt(numRooms)         | transError.std.mean              | 0.67538556756     | 0.00108388388235  | 
| numRooms               | log(transError.std.mean)         | 0.668040007771    | 0.00128581189546  | 
| numRooms               | sqrt(transError.std.mean)        | 0.667683857584    | 0.00129635604121  | 
| numRooms               | transError.std.mean              | 0.66041214859     | 0.00152809742721  | 
| log(avgRoomWallRatio)  | sqrt(rotError.numSamples.mean)   | -0.657751605903   | 0.00162114313955  | 
| log(avgRoomWallRatio)  | sqrt(transError.numSamples.mean) | -0.657751605903   | 0.00162114313955  | 
| log(avgRoomWallRatio)  | sqrt(rotError.numSamples.std)    | -0.651240141821   | 0.00186910299729  | 
| log(avgRoomWallRatio)  | sqrt(transError.numSamples.std)  | -0.651240141821   | 0.00186910299729  | 
| log(perimeter)         | transError.std.mean              | 0.640387622797    | 0.00235272195663  | 
| sqrt(perimeter)        | transError.std.mean              | 0.635102954002    | 0.00262359493703  | 
| log(perimeter)         | sqrt(transError.std.mean)        | 0.634817269742    | 0.00263894867274  | 
| sqrt(perimeter)        | sqrt(transError.std.mean)        | 0.624453327773    | 0.00324884314549  | 
| log(perimeter)         | log(transError.std.mean)         | 0.622446294718    | 0.00337952371873  | 
| perimeter              | transError.std.mean              | 0.621428430324    | 0.0034474478347   | 
| sqrt(perimeter)        | log(transError.std.mean)         | 0.607583449595    | 0.00448968452815  | 
| perimeter              | sqrt(transError.std.mean)        | 0.605256999849    | 0.00468801726735  | 
| log(numRooms)          | log(rotError.numSamples.mean)    | 0.596951535607    | 0.0054560148372   | 
| log(numRooms)          | log(transError.numSamples.mean)  | 0.596951535607    | 0.0054560148372   | 
| log(numRooms)          | log(transError.mean.std)         | 0.595365697632    | 0.00561381552146  | 
| log(area)              | log(transError.std.mean)         | 0.585655275609    | 0.00666406482057  | 
| perimeter              | log(transError.std.mean)         | 0.583521323488    | 0.00691519917056  | 
| sqrt(area)             | log(transError.std.mean)         | 0.57793124456     | 0.00761003717892  | 
| sqrt(area)             | sqrt(transError.std.mean)        | 0.577185683959    | 0.00770687578864  | 
| sqrt(numRooms)         | log(transError.mean.std)         | 0.57698359334     | 0.00773329753329  | 
| log(area)              | sqrt(transError.std.mean)        | 0.576755110428    | 0.00776325899258  | 
| sqrt(area)             | transError.std.mean              | 0.571678471968    | 0.00845383879561  | 
| area                   | transError.std.mean              | 0.567799446708    | 0.00901460622135  | 
| area                   | sqrt(transError.std.mean)        | 0.564956541499    | 0.00944453087377  | 
| log(area)              | transError.std.mean              | 0.563107627733    | 0.00973298298278  | 
| log(avgRoomWallRatio)  | log(rotError.numSamples.mean)    | -0.561961531322   | 0.00991535519922  | 
| log(avgRoomWallRatio)  | log(transError.numSamples.mean)  | -0.561961531322   | 0.00991535519922  | 
| log(area)              | log(transError.mean.mean)        | 0.560595886307    | 0.0101362791683   | 
| sqrt(numRooms)         | log(rotError.numSamples.mean)    | 0.559350843214    | 0.0103411615617   | 
| sqrt(numRooms)         | log(transError.numSamples.mean)  | 0.559350843214    | 0.0103411615617   | 
| perimeter              | log(rotError.std.mean)           | -0.559188774766   | 0.0103680768258   | 
| log(perimeter)         | log(transError.mean.mean)        | 0.558206070727    | 0.0105324983626   | 
| area                   | log(transError.std.mean)         | 0.557438313125    | 0.0106624230296   | 
| sqrt(avgRoomWallRatio) | sqrt(rotError.numSamples.mean)   | -0.554021492995   | 0.0112565039621   | 
| sqrt(avgRoomWallRatio) | sqrt(transError.numSamples.mean) | -0.554021492995   | 0.0112565039621   | 
| numRooms               | log(transError.mean.std)         | 0.551987235884    | 0.0116227475002   | 
| log(area)              | sqrt(transError.mean.mean)       | 0.545698348276    | 0.0128164216495   | 
| log(perimeter)         | sqrt(transError.mean.mean)       | 0.544480587524    | 0.0130586079124   | 
| sqrt(avgRoomWallRatio) | rotError.numSamples.mean         | -0.540053256819   | 0.0139704152316   | 
| sqrt(avgRoomWallRatio) | transError.numSamples.mean       | -0.540053256819   | 0.0139704152316   | 
| sqrt(avgRoomWallRatio) | rotError.numSamples.std          | -0.53499192899    | 0.0150748933834   | 
| sqrt(avgRoomWallRatio) | transError.numSamples.std        | -0.53499192899    | 0.0150748933834   | 
| log(avgRoomWallRatio)  | log(rotError.numSamples.std)     | -0.531441558312   | 0.0158907147579   | 
| log(avgRoomWallRatio)  | log(transError.numSamples.std)   | -0.531441558312   | 0.0158907147579   | 
| sqrt(area)             | log(transError.mean.mean)        | 0.530026016721    | 0.0162256998127   | 
| sqrt(avgRoomWallRatio) | sqrt(rotError.numSamples.std)    | -0.525113630725   | 0.017432380102    | 
| sqrt(avgRoomWallRatio) | sqrt(transError.numSamples.std)  | -0.525113630725   | 0.017432380102    | 
| sqrt(perimeter)        | log(rotError.std.mean)           | -0.523524918865   | 0.0178376356591   | 
| log(area)              | transError.mean.mean             | 0.523083884876    | 0.0179514619643   | 
| log(perimeter)         | transError.mean.mean             | 0.522744865638    | 0.0180393534108   | 
| area                   | log(rotError.std.mean)           | -0.520502948555   | 0.0186292689972   | 
| numRooms               | log(rotError.numSamples.mean)    | 0.519635380835    | 0.0188616433536   | 
| numRooms               | log(transError.numSamples.mean)  | 0.519635380835    | 0.0188616433536   | 
| sqrt(perimeter)        | log(transError.mean.mean)        | 0.516162085905    | 0.0198152241303   | 
| sqrt(area)             | sqrt(transError.mean.mean)       | 0.514350767368    | 0.0203275345366   | 
| perimeter              | sqrt(rotError.std.mean)          | -0.509377237746   | 0.0217886322899   | 
| sqrt(avgRoomWallRatio) | log(rotError.numSamples.mean)    | -0.50621183521    | 0.0227611563438   | 
| sqrt(avgRoomWallRatio) | log(transError.numSamples.mean)  | -0.50621183521    | 0.0227611563438   | 
| sqrt(perimeter)        | sqrt(transError.mean.mean)       | 0.501771473397    | 0.024183059451    | 
| log(numRooms)          | log(rotError.numSamples.std)     | 0.497200115475    | 0.0257194171116   | 
| log(numRooms)          | log(transError.numSamples.std)   | 0.497200115475    | 0.0257194171116   | 
| sqrt(area)             | log(rotError.std.mean)           | -0.494972138008   | 0.0264956077924   | 
| log(numRooms)          | sqrt(transError.mean.std)        | 0.493334472602    | 0.0270778302377   | 
| sqrt(area)             | transError.mean.mean             | 0.491116098245    | 0.0278825277064   | 
| area                   | log(transError.mean.mean)        | 0.484349034232    | 0.030453985381    | 
| log(numRooms)          | sqrt(rotError.std.mean)          | -0.484139206498   | 0.0305365904468   | 
| sqrt(numRooms)         | sqrt(transError.mean.std)        | 0.482288382648    | 0.0312728555168   | 
| log(numRooms)          | rotError.std.mean                | -0.481160795772   | 0.0317281829733   | 
| sqrt(perimeter)        | sqrt(rotError.std.mean)          | -0.480239183816   | 0.0321041760945   | 
| log(numRooms)          | log(rotError.std.mean)           | -0.479933009707   | 0.0322298552911   | 
| log(perimeter)         | log(rotError.std.mean)           | -0.479763773015   | 0.03229948899     | 
| sqrt(perimeter)        | transError.mean.mean             | 0.479445745901    | 0.0324306618815   | 
| area                   | sqrt(rotError.std.mean)          | -0.476733284075   | 0.0335664411309   | 
| area                   | sqrt(transError.mean.mean)       | 0.467910808304    | 0.0374766478927   | 
| perimeter              | log(transError.mean.mean)        | 0.466217049912    | 0.0382662264114   | 
| numRooms               | sqrt(transError.mean.std)        | 0.46604507024     | 0.038347114445    | 
| sqrt(numRooms)         | log(rotError.std.mean)           | -0.463606332037   | 0.0395084790839   | 
| sqrt(numRooms)         | sqrt(rotError.std.mean)          | -0.462396307328   | 0.0400947343926   | 
| avgRoomWallRatio       | sqrt(rotError.numSamples.mean)   | -0.461912510498   | 0.0403310093027   | 
| avgRoomWallRatio       | sqrt(transError.numSamples.mean) | -0.461912510498   | 0.0403310093027   | 
| perimeter              | rotError.std.mean                | -0.459386448116   | 0.0415822330881   | 
| sqrt(numRooms)         | log(rotError.numSamples.std)     | 0.458588205192    | 0.0419837972251   | 
| sqrt(numRooms)         | log(transError.numSamples.std)   | 0.458588205192    | 0.0419837972251   | 
| log(area)              | log(rotError.std.mean)           | -0.456881346806   | 0.0428524977132   | 
| sqrt(avgRoomWallRatio) | log(rotError.numSamples.std)     | -0.4565924073     | 0.0430009152666   | 
| sqrt(avgRoomWallRatio) | log(transError.numSamples.std)   | -0.4565924073     | 0.0430009152666   | 
| log(avgRoomWallRatio)  | transError.std.std               | -0.45603835621    | 0.0432866200522   | 
| sqrt(area)             | sqrt(rotError.std.mean)          | -0.455772146318   | 0.0434244148975   | 
| sqrt(numRooms)         | rotError.std.mean                | -0.455469164292   | 0.043581654985    | 
| log(perimeter)         | log(transError.mean.std)         | 0.453205385918    | 0.04477043574     | 
| log(wallRatio)         | log(rotError.mean.mean)          | 0.4531380176      | 0.0448061915447   | 
| perimeter              | sqrt(transError.mean.mean)       | 0.451242728478    | 0.0458211589894   | 
| avgRoomWallRatio       | log(rotError.numSamples.mean)    | -0.447718703358   | 0.047755254089    | 
| avgRoomWallRatio       | log(transError.numSamples.mean)  | -0.447718703358   | 0.047755254089    | 
| numRooms               | log(rotError.std.mean)           | -0.447069273533   | 0.0481184150084   | 
| area                   | transError.mean.mean             | 0.444109325262    | 0.0498005145839   | 
| log(perimeter)         | sqrt(rotError.std.mean)          | -0.44217587323    | 0.0509233345845   | 
| numRooms               | sqrt(rotError.std.mean)          | -0.440870652741   | 0.0516921938064   | 
| sqrt(perimeter)        | rotError.std.mean                | -0.435851944235   | 0.0547314035265   | 
| log(wallRatio)         | sqrt(rotError.mean.mean)         | 0.433838291672    | 0.0559883460495   | 
| area                   | rotError.std.mean                | -0.431681101446   | 0.0573591115577   | 
| numRooms               | rotError.std.mean                | -0.430413435852   | 0.0581764366294   | 
| perimeter              | transError.mean.mean             | 0.428428988456    | 0.0594736066802   | 
| avgRoomWallRatio       | rotError.numSamples.mean         | -0.425378637047   | 0.0615100959988   | 
| avgRoomWallRatio       | transError.numSamples.mean       | -0.425378637047   | 0.0615100959988   | 
| log(area)              | sqrt(rotError.std.mean)          | -0.422597171621   | 0.0634126197201   | 
| numRooms               | log(rotError.numSamples.std)     | 0.418372388934    | 0.0663868593775   | 
| numRooms               | log(transError.numSamples.std)   | 0.418372388934    | 0.0663868593775   | 
| avgRoomWallRatio       | sqrt(rotError.numSamples.std)    | -0.416422153485   | 0.0677946888196   | 
| avgRoomWallRatio       | sqrt(transError.numSamples.std)  | -0.416422153485   | 0.0677946888196   | 
| avgRoomPerimeter       | log(rotError.numSamples.mean)    | -0.416066042249   | 0.0680541596136   | 
| avgRoomPerimeter       | log(transError.numSamples.mean)  | -0.416066042249   | 0.0680541596136   | 
| sqrt(area)             | rotError.std.mean                | -0.414562207546   | 0.0691581180011   | 
| log(avgRoomWallRatio)  | transError.mean.std              | -0.414344315131   | 0.0693191792356   | 
| log(wallRatio)         | rotError.mean.mean               | 0.410525657625    | 0.0721877324667   | 
| avgRoomWallRatio       | rotError.numSamples.std          | -0.406820575586   | 0.0750549245582   | 
| avgRoomWallRatio       | transError.numSamples.std        | -0.406820575586   | 0.0750549245582   | 
| sqrt(wallRatio)        | log(rotError.mean.mean)          | 0.405120738991    | 0.0763983999558   | 
| log(area)              | log(transError.mean.std)         | 0.404557145001    | 0.0768477682613   | 
| log(perimeter)         | rotError.std.mean                | -0.402699768657   | 0.0783426337605   | 
| log(numRooms)          | sqrt(rotError.numSamples.mean)   | 0.400575509246    | 0.0800786663493   | 
| log(numRooms)          | sqrt(transError.numSamples.mean) | 0.400575509246    | 0.0800786663493   | 
| log(avgRoomWallRatio)  | sqrt(transError.std.std)         | -0.399297549495   | 0.0811367254708   | 
| avgRoomWallRatio       | log(rotError.numSamples.std)     | -0.390896230207   | 0.0883520359367   | 
| avgRoomWallRatio       | log(transError.numSamples.std)   | -0.390896230207   | 0.0883520359367   | 
| log(perimeter)         | log(transError.std.std)          | 0.390768263976    | 0.0884654680907   | 
| log(numRooms)          | transError.mean.std              | 0.390397562087    | 0.0887946716577   | 
| sqrt(avgRoomPerimeter) | log(rotError.numSamples.mean)    | -0.390389198887   | 0.0888021090199   | 
| sqrt(avgRoomPerimeter) | log(transError.numSamples.mean)  | -0.390389198887   | 0.0888021090199   | 
| log(avgRoomWallRatio)  | transError.std.mean              | -0.390359105642   | 0.0888288746227   | 
| log(avgRoomWallRatio)  | sqrt(transError.mean.std)        | -0.386406551487   | 0.0923962147245   | 
| log(area)              | rotError.std.mean                | -0.385684792629   | 0.0930588106603   | 
| sqrt(wallRatio)        | sqrt(rotError.mean.mean)         | 0.384834748579    | 0.0938436344849   | 
| log(perimeter)         | sqrt(transError.mean.std)        | 0.384246195875    | 0.0943898629176   | 
| sqrt(numRooms)         | transError.mean.std              | 0.383947290989    | 0.0946681622555   | 
| log(avgRoomWallRatio)  | sqrt(transError.std.mean)        | -0.383203511472   | 0.0953632735779   | 
| avgRoomArea            | log(rotError.numSamples.mean)    | -0.377681213098   | 0.100641420658    | 
| avgRoomArea            | log(transError.numSamples.mean)  | -0.377681213098   | 0.100641420658    | 
| sqrt(perimeter)        | log(transError.mean.std)         | 0.376907785268    | 0.101397284762    | 
| numRooms               | transError.mean.std              | 0.373672901173    | 0.104603493047    | 
| log(avgRoomWallRatio)  | log(transError.std.mean)         | -0.373580000085   | 0.104696643459    | 
| sqrt(avgRoomArea)      | log(rotError.numSamples.mean)    | -0.370267849479   | 0.108057116799    | 
| sqrt(avgRoomArea)      | log(transError.numSamples.mean)  | -0.370267849479   | 0.108057116799    | 
| sqrt(numRooms)         | sqrt(rotError.numSamples.mean)   | 0.369955009352    | 0.108378502811    | 
| sqrt(numRooms)         | sqrt(transError.numSamples.mean) | 0.369955009352    | 0.108378502811    | 
| log(perimeter)         | log(rotError.numSamples.mean)    | 0.365858601266    | 0.112650770396    | 
| log(perimeter)         | log(transError.numSamples.mean)  | 0.365858601266    | 0.112650770396    | 
| sqrt(perimeter)        | log(transError.std.std)          | 0.365332103623    | 0.113208535275    | 
| sqrt(avgRoomWallRatio) | transError.mean.std              | -0.363740099822   | 0.114907169661    | 
| avgRoomWallRatio       | rotError.std.mean                | 0.362636947078    | 0.116094900593    | 
| sqrt(area)             | log(transError.mean.std)         | 0.362162278702    | 0.116608663315    | 
| sqrt(wallRatio)        | rotError.mean.mean               | 0.361300723086    | 0.117545341249    | 
| log(avgRoomArea)       | rotError.numSamples.mean         | -0.361270247643   | 0.117578572413    | 
| log(avgRoomArea)       | transError.numSamples.mean       | -0.361270247643   | 0.117578572413    | 
| log(avgRoomPerimeter)  | log(rotError.numSamples.mean)    | -0.361030283076   | 0.117840470909    | 
| log(avgRoomPerimeter)  | log(transError.numSamples.mean)  | -0.361030283076   | 0.117840470909    | 
| log(avgRoomWallRatio)  | rotError.mean.std                | -0.360755537296   | 0.118140842802    | 
| log(wallRatio)         | sqrt(rotError.numSamples.std)    | 0.358063284428    | 0.121113279339    | 
| log(wallRatio)         | sqrt(transError.numSamples.std)  | 0.358063284428    | 0.121113279339    | 
| log(avgRoomArea)       | sqrt(rotError.numSamples.mean)   | -0.355296139663   | 0.124223696842    | 
| log(avgRoomArea)       | sqrt(transError.numSamples.mean) | -0.355296139663   | 0.124223696842    | 
| avgRoomPerimeter       | log(rotError.numSamples.std)     | -0.353173700177   | 0.126647698309    | 
| avgRoomPerimeter       | log(transError.numSamples.std)   | -0.353173700177   | 0.126647698309    | 
| log(avgRoomArea)       | log(rotError.numSamples.mean)    | -0.352689765478   | 0.127205066603    | 
| log(avgRoomArea)       | log(transError.numSamples.mean)  | -0.352689765478   | 0.127205066603    | 
| sqrt(avgRoomArea)      | sqrt(rotError.numSamples.mean)   | -0.351151047938   | 0.128988853501    | 
| sqrt(avgRoomArea)      | sqrt(transError.numSamples.mean) | -0.351151047938   | 0.128988853501    | 
| log(avgRoomArea)       | rotError.numSamples.std          | -0.350381117251   | 0.129888040739    | 
| log(avgRoomArea)       | transError.numSamples.std        | -0.350381117251   | 0.129888040739    | 
| log(avgRoomPerimeter)  | rotError.numSamples.mean         | -0.347986129015   | 0.13271349953     | 
| log(avgRoomPerimeter)  | transError.numSamples.mean       | -0.347986129015   | 0.13271349953     | 
| log(wallRatio)         | rotError.numSamples.std          | 0.347564330525    | 0.133215576943    | 
| log(wallRatio)         | transError.numSamples.std        | 0.347564330525    | 0.133215576943    | 
| sqrt(avgRoomPerimeter) | sqrt(rotError.numSamples.mean)   | -0.347556531213   | 0.133224873286    | 
| sqrt(avgRoomPerimeter) | sqrt(transError.numSamples.mean) | -0.347556531213   | 0.133224873286    | 
| log(wallRatio)         | log(rotError.mean.std)           | 0.34621269865     | 0.134833501545    | 
| log(avgRoomPerimeter)  | sqrt(rotError.numSamples.mean)   | -0.346128927899   | 0.134934230826    | 
| log(avgRoomPerimeter)  | sqrt(transError.numSamples.mean) | -0.346128927899   | 0.134934230826    | 
| log(wallRatio)         | rotError.numSamples.mean         | 0.344533448075    | 0.136862850095    | 
| log(wallRatio)         | transError.numSamples.mean       | 0.344533448075    | 0.136862850095    | 
| avgRoomPerimeter       | sqrt(rotError.numSamples.mean)   | -0.343307190957   | 0.138358294851    | 
| avgRoomPerimeter       | sqrt(transError.numSamples.mean) | -0.343307190957   | 0.138358294851    | 
| log(avgRoomWallRatio)  | log(transError.std.std)          | -0.34273116332    | 0.139064726597    | 
| log(perimeter)         | sqrt(transError.std.std)         | 0.342105382476    | 0.13983504566     | 
| sqrt(avgRoomPerimeter) | log(rotError.numSamples.std)     | -0.340364843906   | 0.141993360941    | 
| sqrt(avgRoomPerimeter) | log(transError.numSamples.std)   | -0.340364843906   | 0.141993360941    | 
| perimeter              | log(transError.std.std)          | 0.340360560659    | 0.141998700938    | 
| log(avgRoomArea)       | sqrt(rotError.numSamples.std)    | -0.340215608869   | 0.142179497848    | 
| log(avgRoomArea)       | sqrt(transError.numSamples.std)  | -0.340215608869   | 0.142179497848    | 
| numRooms               | sqrt(rotError.numSamples.mean)   | 0.338425547807    | 0.144425544736    | 
| numRooms               | sqrt(transError.numSamples.mean) | 0.338425547807    | 0.144425544736    | 
| sqrt(avgRoomArea)      | rotError.numSamples.mean         | -0.338097380228   | 0.144839985464    | 
| sqrt(avgRoomArea)      | transError.numSamples.mean       | -0.338097380228   | 0.144839985464    | 
| avgRoomWallRatio       | sqrt(rotError.std.mean)          | 0.337101093716    | 0.146103286172    | 
| log(wallRatio)         | sqrt(rotError.numSamples.mean)   | 0.335992480008    | 0.147518049655    | 
| log(wallRatio)         | sqrt(transError.numSamples.mean) | 0.335992480008    | 0.147518049655    | 
| avgRoomArea            | sqrt(rotError.numSamples.mean)   | -0.33596272891    | 0.14755614797     | 
| avgRoomArea            | sqrt(transError.numSamples.mean) | -0.33596272891    | 0.14755614797     | 
| sqrt(avgRoomArea)      | log(rotError.numSamples.std)     | -0.334659914013   | 0.149231234261    | 
| sqrt(avgRoomArea)      | log(transError.numSamples.std)   | -0.334659914013   | 0.149231234261    | 
| log(avgRoomArea)       | log(rotError.numSamples.std)     | -0.333254471709   | 0.151053087263    | 
| log(avgRoomArea)       | log(transError.numSamples.std)   | -0.333254471709   | 0.151053087263    | 
| wallRatio              | log(rotError.mean.mean)          | 0.332893542686    | 0.151523441012    | 
| area                   | log(rotError.std.std)            | -0.332427474455   | 0.152132315708    | 
| sqrt(avgRoomWallRatio) | sqrt(transError.mean.std)        | -0.331638762828   | 0.153166565765    | 
| log(avgRoomPerimeter)  | rotError.numSamples.std          | -0.331589939581   | 0.153230748595    | 
| log(avgRoomPerimeter)  | transError.numSamples.std        | -0.331589939581   | 0.153230748595    | 
| sqrt(perimeter)        | log(rotError.numSamples.mean)    | 0.329930842608    | 0.155422907211    | 
| sqrt(perimeter)        | log(transError.numSamples.mean)  | 0.329930842608    | 0.155422907211    | 
| sqrt(avgRoomPerimeter) | rotError.numSamples.mean         | -0.329748792279   | 0.155664766425    | 
| sqrt(avgRoomPerimeter) | transError.numSamples.mean       | -0.329748792279   | 0.155664766425    | 
| sqrt(avgRoomArea)      | sqrt(rotError.numSamples.std)    | -0.3292939223     | 0.156270214627    | 
| sqrt(avgRoomArea)      | sqrt(transError.numSamples.std)  | -0.3292939223     | 0.156270214627    | 
| avgRoomArea            | log(rotError.numSamples.std)     | -0.327974412095   | 0.158035756       | 
| avgRoomArea            | log(transError.numSamples.std)   | -0.327974412095   | 0.158035756       | 
| sqrt(avgRoomArea)      | rotError.numSamples.std          | -0.32779678677    | 0.158274472986    | 
| sqrt(avgRoomArea)      | transError.numSamples.std        | -0.32779678677    | 0.158274472986    | 
| sqrt(wallRatio)        | sqrt(rotError.numSamples.std)    | 0.32654867874     | 0.159958884994    | 
| sqrt(wallRatio)        | sqrt(transError.numSamples.std)  | 0.32654867874     | 0.159958884994    | 
| perimeter              | log(rotError.std.std)            | -0.325880005835   | 0.160866382041    | 
| log(avgRoomPerimeter)  | log(rotError.numSamples.std)     | -0.323662701597   | 0.163901028894    | 
| log(avgRoomPerimeter)  | log(transError.numSamples.std)   | -0.323662701597   | 0.163901028894    | 
| log(avgRoomPerimeter)  | sqrt(rotError.numSamples.std)    | -0.323068258244   | 0.164721247666    | 
| log(avgRoomPerimeter)  | sqrt(transError.numSamples.std)  | -0.323068258244   | 0.164721247666    | 
| sqrt(avgRoomWallRatio) | rotError.mean.std                | -0.322066703349   | 0.166109580335    | 
| log(perimeter)         | transError.mean.std              | 0.321293704324    | 0.167186575164    | 
| log(area)              | log(transError.std.std)          | 0.318756638839    | 0.170755035278    | 
| sqrt(perimeter)        | sqrt(transError.std.std)         | 0.318678406435    | 0.17086589306     | 
| avgRoomWallRatio       | transError.mean.mean             | -0.31837052267    | 0.171302652237    | 
| avgRoomArea            | log(rotError.mean.mean)          | -0.317288321882   | 0.172843902165    | 
| sqrt(avgRoomWallRatio) | transError.mean.mean             | -0.316384910214   | 0.174137755894    | 
| avgRoomArea            | sqrt(rotError.mean.mean)         | -0.315981182332   | 0.174718099977    | 
| sqrt(avgRoomPerimeter) | sqrt(rotError.numSamples.std)    | -0.315495992117   | 0.175417286267    | 
| sqrt(avgRoomPerimeter) | sqrt(transError.numSamples.std)  | -0.315495992117   | 0.175417286267    | 
| sqrt(wallRatio)        | sqrt(rotError.numSamples.mean)   | 0.315471144935    | 0.175453143694    | 
| sqrt(wallRatio)        | sqrt(transError.numSamples.mean) | 0.315471144935    | 0.175453143694    | 
| log(avgRoomWallRatio)  | sqrt(rotError.mean.std)          | -0.315070708296   | 0.176031710191    | 
| sqrt(area)             | log(rotError.std.std)            | -0.314763882996   | 0.1764759017      | 
| sqrt(perimeter)        | sqrt(transError.mean.std)        | 0.314667120543    | 0.176616143004    | 
| log(avgRoomWallRatio)  | log(transError.mean.std)         | -0.314359159293   | 0.177062987235    | 
| sqrt(avgRoomWallRatio) | rotError.std.mean                | 0.313820528745    | 0.177846375218    | 
| log(wallRatio)         | sqrt(rotError.mean.std)          | 0.313235183518    | 0.178700374148    | 
| wallRatio              | sqrt(rotError.mean.mean)         | 0.312262123163    | 0.180126194867    | 
| perimeter              | log(rotError.mean.mean)          | -0.312150387535   | 0.180290413268    | 
| sqrt(avgRoomPerimeter) | rotError.numSamples.std          | -0.311694563581   | 0.18096139249     | 
| sqrt(avgRoomPerimeter) | transError.numSamples.std        | -0.311694563581   | 0.18096139249     | 
| sqrt(wallRatio)        | rotError.numSamples.mean         | 0.311531798963    | 0.181201394066    | 
| sqrt(wallRatio)        | transError.numSamples.mean       | 0.311531798963    | 0.181201394066    | 
| sqrt(avgRoomWallRatio) | transError.std.mean              | -0.311342457273   | 0.181480855833    | 
| sqrt(area)             | log(transError.std.std)          | 0.310688065425    | 0.182448964889    | 
| sqrt(wallRatio)        | rotError.numSamples.std          | 0.310178703935    | 0.183204932335    | 
| sqrt(wallRatio)        | transError.numSamples.std        | 0.310178703935    | 0.183204932335    | 
| avgRoomArea            | rotError.mean.mean               | -0.309559116849   | 0.184127345234    | 
| area                   | log(transError.mean.std)         | 0.308254700021    | 0.186079555906    | 
| avgRoomWallRatio       | log(rotError.std.mean)           | 0.306927470757    | 0.188080203341    | 
| sqrt(avgRoomWallRatio) | sqrt(transError.std.mean)        | -0.306554928083   | 0.188644364767    | 
| avgRoomArea            | rotError.numSamples.mean         | -0.306471666262   | 0.188770608324    | 
| avgRoomArea            | transError.numSamples.mean       | -0.306471666262   | 0.188770608324    | 
| avgRoomArea            | sqrt(rotError.numSamples.std)    | -0.306440300157   | 0.188818181113    | 
| avgRoomArea            | sqrt(transError.numSamples.std)  | -0.306440300157   | 0.188818181113    | 
| avgRoomPerimeter       | rotError.numSamples.mean         | -0.305756933094   | 0.189856645074    | 
| avgRoomPerimeter       | transError.numSamples.mean       | -0.305756933094   | 0.189856645074    | 
| avgRoomWallRatio       | transError.mean.std              | -0.305084476608   | 0.190882274393    | 
| sqrt(avgRoomWallRatio) | sqrt(transError.mean.mean)       | -0.301385898493   | 0.196589909697    | 
| avgRoomPerimeter       | sqrt(rotError.numSamples.std)    | -0.30114450056    | 0.196966359092    | 
| avgRoomPerimeter       | sqrt(transError.numSamples.std)  | -0.30114450056    | 0.196966359092    | 
| area                   | log(transError.std.std)          | 0.301060416132    | 0.197097598178    | 
| sqrt(perimeter)        | log(rotError.std.std)            | -0.300850382965   | 0.197425673658    | 
| sqrt(avgRoomWallRatio) | log(transError.std.mean)         | -0.300556434468   | 0.197885439084    | 
| log(area)              | sqrt(transError.mean.std)        | 0.299953323399    | 0.19883100509     | 
| sqrt(avgRoomArea)      | log(rotError.mean.mean)          | -0.299887717196   | 0.198934045036    | 
| sqrt(wallRatio)        | log(rotError.mean.std)           | 0.299396450374    | 0.199706753134    | 
| log(wallRatio)         | transError.mean.std              | 0.29922793444     | 0.199972270606    | 
| avgRoomWallRatio       | sqrt(transError.mean.mean)       | -0.298748882584   | 0.200728361298    | 
| perimeter              | sqrt(transError.std.std)         | 0.296275896413    | 0.204661790928    | 
| perimeter              | log(transError.mean.std)         | 0.295558329586    | 0.205812639165    | 
| sqrt(avgRoomArea)      | sqrt(rotError.mean.mean)         | -0.295555814511   | 0.205816680429    | 
| avgRoomArea            | rotError.numSamples.std          | -0.295293567522   | 0.206238352444    | 
| avgRoomArea            | transError.numSamples.std        | -0.295293567522   | 0.206238352444    | 
| log(avgRoomWallRatio)  | transError.mean.mean             | -0.29182780818    | 0.211864880642    | 
| log(perimeter)         | log(rotError.numSamples.std)     | 0.291463342389    | 0.212462405661    | 
| log(perimeter)         | log(transError.numSamples.std)   | 0.291463342389    | 0.212462405661    | 
| log(wallRatio)         | sqrt(transError.mean.std)        | 0.2902940248      | 0.214386949937    | 
| log(wallRatio)         | transError.mean.mean             | 0.289841493439    | 0.215134829401    | 
| area                   | sqrt(rotError.std.std)           | -0.289776703056   | 0.215242046094    | 
| wallRatio              | rotError.mean.mean               | 0.289325643979    | 0.215989444281    | 
| log(numRooms)          | log(rotError.std.std)            | -0.289289251171   | 0.216049820951    | 
| sqrt(wallRatio)        | transError.mean.mean             | 0.289087881241    | 0.216384099848    | 
| log(area)              | log(rotError.std.std)            | -0.288702682329   | 0.21702448633     | 
| sqrt(avgRoomArea)      | rotError.mean.mean               | -0.286961547424   | 0.219934622456    | 
| log(wallRatio)         | rotError.mean.std                | 0.286685836007    | 0.220397781277    | 
| perimeter              | log(rotError.numSamples.mean)    | 0.286617090713    | 0.220513363769    | 
| perimeter              | log(transError.numSamples.mean)  | 0.286617090713    | 0.220513363769    | 
| sqrt(wallRatio)        | log(rotError.numSamples.std)     | 0.285621762094    | 0.222191275088    | 
| sqrt(wallRatio)        | log(transError.numSamples.std)   | 0.285621762094    | 0.222191275088    | 
| log(wallRatio)         | log(rotError.numSamples.std)     | 0.285231236819    | 0.222851892383    | 
| log(wallRatio)         | log(transError.numSamples.std)   | 0.285231236819    | 0.222851892383    | 
| sqrt(avgRoomWallRatio) | sqrt(rotError.std.mean)          | 0.285224601042    | 0.222863128626    | 
| avgRoomPerimeter       | rotError.numSamples.std          | -0.285174074558   | 0.222948696381    | 
| avgRoomPerimeter       | transError.numSamples.std        | -0.285174074558   | 0.222948696381    | 
| log(avgRoomWallRatio)  | sqrt(transError.mean.mean)       | -0.284367697248   | 0.224317221753    | 
| perimeter              | sqrt(rotError.std.std)           | -0.283332809436   | 0.226081579287    | 
| sqrt(avgRoomWallRatio) | transError.std.std               | -0.282583949649   | 0.227363920341    | 
| log(perimeter)         | transError.std.std               | 0.28102694464     | 0.230045257727    | 
| sqrt(avgRoomWallRatio) | sqrt(rotError.mean.std)          | -0.280561586572   | 0.23085062676     | 
| sqrt(avgRoomWallRatio) | log(transError.mean.mean)        | -0.27835294286    | 0.234697941469    | 
| sqrt(wallRatio)        | sqrt(transError.mean.mean)       | 0.277591107461    | 0.236034572969    | 
| avgRoomWallRatio       | sqrt(transError.mean.std)        | -0.275054384221   | 0.240520625921    | 
| log(numRooms)          | sqrt(rotError.std.std)           | -0.274992234752   | 0.240631217561    | 
| log(perimeter)         | log(rotError.std.std)            | -0.27480580465    | 0.240963156202    | 
| log(numRooms)          | sqrt(rotError.numSamples.std)    | 0.273374262433    | 0.243521829324    | 
| log(numRooms)          | sqrt(transError.numSamples.std)  | 0.273374262433    | 0.243521829324    | 
| avgRoomWallRatio       | rotError.mean.std                | -0.273364213474   | 0.243539851768    | 
| log(avgRoomWallRatio)  | log(transError.mean.mean)        | -0.270516723277   | 0.248681229251    | 
| wallRatio              | transError.mean.mean             | 0.270138844184    | 0.249368692144    | 
| sqrt(wallRatio)        | sqrt(rotError.mean.std)          | 0.270009527572    | 0.24960423197     | 
| avgRoomWallRatio       | log(transError.mean.mean)        | -0.269814828194   | 0.249959129063    | 
| wallRatio              | sqrt(transError.mean.mean)       | 0.268598743364    | 0.252183087075    | 
| log(wallRatio)         | sqrt(transError.mean.mean)       | 0.268568175435    | 0.252239151081    | 
| wallRatio              | sqrt(rotError.numSamples.mean)   | 0.268132306101    | 0.253039433535    | 
| wallRatio              | sqrt(transError.numSamples.mean) | 0.268132306101    | 0.253039433535    | 
| wallRatio              | sqrt(rotError.numSamples.std)    | 0.266043703878    | 0.256896634346    | 
| wallRatio              | sqrt(transError.numSamples.std)  | 0.266043703878    | 0.256896634346    | 
| sqrt(wallRatio)        | transError.mean.std              | 0.26446616375     | 0.259834593428    | 
| sqrt(area)             | sqrt(rotError.std.std)           | -0.264163653322   | 0.260400396894    | 
| sqrt(wallRatio)        | sqrt(transError.mean.std)        | 0.264088383452    | 0.260541299571    | 
| sqrt(perimeter)        | transError.mean.std              | 0.260690153014    | 0.266952873509    | 
| area                   | log(rotError.mean.mean)          | -0.259778353656   | 0.268689917461    | 
| wallRatio              | log(rotError.numSamples.std)     | 0.258999836827    | 0.270178646951    | 
| wallRatio              | log(transError.numSamples.std)   | 0.258999836827    | 0.270178646951    | 
| log(wallRatio)         | log(transError.mean.std)         | 0.258804363535    | 0.270553253435    | 
| sqrt(perimeter)        | transError.std.std               | 0.258575603609    | 0.27099206356     | 
| avgRoomPerimeter       | sqrt(rotError.mean.mean)         | -0.258460221439   | 0.271213560007    | 
| avgRoomPerimeter       | log(rotError.mean.mean)          | -0.257967466963   | 0.272160764132    | 
| wallRatio              | log(transError.mean.mean)        | 0.25752480862     | 0.273013431924    | 
| sqrt(wallRatio)        | log(transError.mean.mean)        | 0.256325340249    | 0.27533228006     | 
| sqrt(area)             | sqrt(transError.mean.std)        | 0.256226556726    | 0.275523796925    | 
| sqrt(avgRoomWallRatio) | log(transError.mean.std)         | -0.255597502027   | 0.276745326471    | 
| log(area)              | log(rotError.numSamples.mean)    | 0.25488056344     | 0.278141618415    | 
| log(area)              | log(transError.numSamples.mean)  | 0.25488056344     | 0.278141618415    | 
| sqrt(perimeter)        | sqrt(rotError.std.std)           | -0.254170135923   | 0.27952954303     | 
| avgRoomPerimeter       | rotError.mean.mean               | -0.25413872951    | 0.279590999174    | 
| sqrt(avgRoomWallRatio) | log(rotError.std.mean)           | 0.253150151144    | 0.281529740371    | 
| sqrt(numRooms)         | log(rotError.std.std)            | -0.252676489947   | 0.28246160215     | 
| log(avgRoomArea)       | log(rotError.mean.mean)          | -0.252338287967   | 0.283128134583    | 
| wallRatio              | rotError.numSamples.mean         | 0.251890180196    | 0.284012768879    | 
| wallRatio              | transError.numSamples.mean       | 0.251890180196    | 0.284012768879    | 
| sqrt(perimeter)        | log(rotError.mean.mean)          | -0.250091816409   | 0.287580193474    | 
| perimeter              | sqrt(rotError.mean.mean)         | -0.249399503034   | 0.288960868531    | 
| sqrt(wallRatio)        | rotError.mean.std                | 0.248954303116    | 0.289850879104    | 
| sqrt(wallRatio)        | log(transError.mean.std)         | 0.248691390498    | 0.290377265447    | 
| wallRatio              | rotError.numSamples.std          | 0.24559347647     | 0.296623922174    | 
| wallRatio              | transError.numSamples.std        | 0.24559347647     | 0.296623922174    | 
| log(avgRoomWallRatio)  | rotError.std.mean                | 0.245464008583    | 0.29688675598     | 
| sqrt(numRooms)         | sqrt(rotError.numSamples.std)    | 0.24379066775     | 0.300296616734    | 
| sqrt(numRooms)         | sqrt(transError.numSamples.std)  | 0.24379066775     | 0.300296616734    | 
| avgRoomWallRatio       | sqrt(rotError.mean.std)          | -0.243249935261   | 0.301403575005    | 
| log(avgRoomArea)       | sqrt(rotError.mean.mean)         | -0.243149769987   | 0.301608900078    | 
| sqrt(avgRoomWallRatio) | sqrt(transError.std.std)         | -0.241619769412   | 0.304755761109    | 
| sqrt(area)             | log(rotError.numSamples.mean)    | 0.240690593012    | 0.306676543362    | 
| sqrt(area)             | log(transError.numSamples.mean)  | 0.240690593012    | 0.306676543362    | 
| sqrt(wallRatio)        | log(rotError.numSamples.mean)    | 0.23891407368     | 0.310369287243    | 
| sqrt(wallRatio)        | log(transError.numSamples.mean)  | 0.23891407368     | 0.310369287243    | 
| perimeter              | sqrt(transError.mean.std)        | 0.238192454888    | 0.311876897512    | 
| perimeter              | transError.std.std               | 0.237912470345    | 0.3124630283      | 
| log(wallRatio)         | log(transError.mean.mean)        | 0.237842499094    | 0.312609612386    | 
| log(numRooms)          | rotError.numSamples.mean         | 0.237548522927    | 0.313225920664    | 
| log(numRooms)          | transError.numSamples.mean       | 0.237548522927    | 0.313225920664    | 
| log(area)              | sqrt(transError.std.std)         | 0.237072400925    | 0.314225638801    | 
| sqrt(perimeter)        | log(rotError.numSamples.std)     | 0.236486761434    | 0.31545793802     | 
| sqrt(perimeter)        | log(transError.numSamples.std)   | 0.236486761434    | 0.31545793802     | 
| sqrt(numRooms)         | log(transError.std.std)          | 0.236255646015    | 0.315945046717    | 
| sqrt(avgRoomPerimeter) | log(rotError.mean.mean)          | -0.235086210871   | 0.31841670977     | 
| sqrt(numRooms)         | sqrt(rotError.std.std)           | -0.234430753367   | 0.319807099       | 
| sqrt(avgRoomPerimeter) | sqrt(rotError.mean.mean)         | -0.234424886001   | 0.319819561508    | 
| numRooms               | log(transError.std.std)          | 0.233838114317    | 0.321067352438    | 
| sqrt(area)             | sqrt(transError.std.std)         | 0.2333859389      | 0.322030898937    | 
| log(numRooms)          | log(transError.std.std)          | 0.23287865506     | 0.323113926505    | 
| log(avgRoomArea)       | rotError.mean.mean               | -0.231179552925   | 0.326757207559    | 
| log(wallRatio)         | log(rotError.numSamples.mean)    | 0.230743414994    | 0.327696307535    | 
| log(wallRatio)         | log(transError.numSamples.mean)  | 0.230743414994    | 0.327696307535    | 
| area                   | rotError.std.std                 | -0.230705419428   | 0.327778195972    | 
| log(area)              | sqrt(rotError.std.std)           | -0.23050245556    | 0.32821583127     | 
| area                   | sqrt(transError.std.std)         | 0.230377978636    | 0.328484402466    | 
| log(numRooms)          | rotError.std.std                 | -0.230371521219   | 0.328498338529    | 
| sqrt(avgRoomPerimeter) | rotError.mean.mean               | -0.229685660161   | 0.329980522441    | 
| log(numRooms)          | sqrt(transError.std.std)         | 0.228793328304    | 0.331914812268    | 
| wallRatio              | log(rotError.numSamples.mean)    | 0.22630439855     | 0.337345291687    | 
| wallRatio              | log(transError.numSamples.mean)  | 0.22630439855     | 0.337345291687    | 
| log(perimeter)         | sqrt(rotError.numSamples.mean)   | 0.225931993321    | 0.33816228609     | 
| log(perimeter)         | sqrt(transError.numSamples.mean) | 0.225931993321    | 0.33816228609     | 
| wallRatio              | log(rotError.mean.std)           | 0.225354533997    | 0.339431428092    | 
| avgRoomArea            | transError.mean.std              | -0.22495608304    | 0.34030876998     | 
| avgRoomArea            | log(transError.mean.mean)        | -0.223517386994   | 0.343487644344    | 
| log(perimeter)         | sqrt(rotError.std.std)           | -0.223414507578   | 0.343715623508    | 
| sqrt(numRooms)         | sqrt(transError.std.std)         | 0.222698750942    | 0.345304171463    | 
| perimeter              | rotError.std.std                 | -0.22218659964    | 0.346443458494    | 
| area                   | log(rotError.numSamples.mean)    | 0.220462241523    | 0.35029536304     | 
| area                   | log(transError.numSamples.mean)  | 0.220462241523    | 0.35029536304     | 
| avgRoomWallRatio       | transError.std.mean              | -0.218249101742   | 0.355275311387    | 
| numRooms               | log(rotError.std.std)            | -0.217043713592   | 0.358004719664    | 
| avgRoomArea            | sqrt(transError.mean.mean)       | -0.216656677988   | 0.358883649329    | 
| wallRatio              | log(transError.mean.std)         | 0.215685118642    | 0.361095443491    | 
| log(numRooms)          | transError.std.std               | 0.214756702181    | 0.363216301231    | 
| wallRatio              | sqrt(transError.mean.std)        | 0.214474556098    | 0.363862238755    | 
| avgRoomWallRatio       | sqrt(transError.std.mean)        | -0.214123388309   | 0.364667108843    | 
| numRooms               | sqrt(rotError.numSamples.std)    | 0.21396970637     | 0.365019664495    | 
| numRooms               | sqrt(transError.numSamples.std)  | 0.21396970637     | 0.365019664495    | 
| log(avgRoomWallRatio)  | sqrt(rotError.std.mean)          | 0.213291579793    | 0.366577649157    | 
| log(avgRoomWallRatio)  | log(rotError.mean.std)           | -0.212919996814   | 0.36743295914     | 
| area                   | sqrt(rotError.mean.mean)         | -0.212673444375   | 0.368001100103    | 
| numRooms               | sqrt(transError.std.std)         | 0.212168355452    | 0.369166556773    | 
| log(area)              | transError.mean.std              | 0.212095340782    | 0.369335206222    | 
| avgRoomArea            | sqrt(transError.mean.std)        | -0.211553862985   | 0.370587278153    | 
| sqrt(avgRoomArea)      | transError.mean.std              | -0.210922289049   | 0.372050719474    | 
| avgRoomArea            | transError.mean.mean             | -0.210755296264   | 0.372438210529    | 
| avgRoomWallRatio       | log(transError.std.mean)         | -0.209878652165   | 0.374476126095    | 
| avgRoomPerimeter       | log(transError.mean.mean)        | -0.20909795553    | 0.37629628608     | 
| sqrt(numRooms)         | rotError.numSamples.mean         | 0.208846152717    | 0.376884415386    | 
| sqrt(numRooms)         | transError.numSamples.mean       | 0.208846152717    | 0.376884415386    | 
| sqrt(avgRoomWallRatio) | log(transError.std.std)          | -0.208115821875   | 0.37859315744     | 
| wallRatio              | transError.mean.std              | 0.206886988685    | 0.381478048823    | 
| avgRoomWallRatio       | log(transError.mean.std)         | -0.203880767273   | 0.388587391688    | 
| area                   | sqrt(transError.mean.std)        | 0.203809576805    | 0.388756636255    | 
| wallRatio              | sqrt(rotError.mean.std)          | 0.202830087883    | 0.391089383021    | 
| log(avgRoomPerimeter)  | log(transError.std.std)          | 0.20197267855     | 0.393137744167    | 
| sqrt(avgRoomArea)      | sqrt(transError.mean.std)        | -0.200886462902   | 0.395741233358    | 
| avgRoomPerimeter       | sqrt(transError.mean.mean)       | -0.200490011859   | 0.396693829379    | 
| sqrt(area)             | log(rotError.mean.mean)          | -0.200177153369   | 0.397446460182    | 
| sqrt(numRooms)         | transError.std.std               | 0.199865208884    | 0.398197674811    | 
| sqrt(area)             | rotError.std.std                 | -0.19932403055    | 0.399502775355    | 
| sqrt(avgRoomPerimeter) | log(transError.std.std)          | 0.198681311971    | 0.401055799065    | 
| log(avgRoomPerimeter)  | log(rotError.mean.mean)          | -0.19659236044    | 0.406126223962    | 
| log(wallRatio)         | log(rotError.std.std)            | 0.194973754559    | 0.410078918147    | 
| numRooms               | sqrt(rotError.std.std)           | -0.194376856586   | 0.411541818753    | 
| log(avgRoomPerimeter)  | sqrt(rotError.mean.mean)         | -0.194347613998   | 0.411613560239    | 
| sqrt(avgRoomArea)      | log(transError.std.std)          | 0.193943133501    | 0.412606576438    | 
| avgRoomPerimeter       | transError.mean.mean             | -0.192356692867   | 0.41651385099     | 
| perimeter              | transError.mean.std              | 0.192150264434    | 0.417023729378    | 
| log(avgRoomArea)       | log(transError.std.std)          | 0.191466430807    | 0.418715198961    | 
| sqrt(perimeter)        | rotError.std.std                 | -0.189808050247   | 0.422832501545    | 
| sqrt(perimeter)        | sqrt(rotError.mean.mean)         | -0.189701185161   | 0.423098558788    | 
| wallRatio              | rotError.mean.std                | 0.189589250533    | 0.42337733345     | 
| log(avgRoomPerimeter)  | rotError.mean.mean               | -0.189031230835   | 0.424768553365    | 
| log(wallRatio)         | sqrt(rotError.std.std)           | 0.18835944828     | 0.426446632509    | 
| avgRoomArea            | log(transError.std.std)          | 0.188172710625    | 0.42691372038     | 
| avgRoomPerimeter       | transError.mean.std              | -0.187918290573   | 0.427550540825    | 
| log(area)              | log(rotError.numSamples.std)     | 0.187669249991    | 0.428174385578    | 
| log(area)              | log(transError.numSamples.std)   | 0.187669249991    | 0.428174385578    | 
| log(perimeter)         | rotError.mean.std                | 0.187539786089    | 0.428498882775    | 
| sqrt(numRooms)         | rotError.std.std                 | -0.187366746725   | 0.428932804552    | 
| perimeter              | rotError.mean.mean               | -0.1871924484     | 0.42937011926     | 
| avgRoomPerimeter       | log(transError.std.std)          | 0.186707351811    | 0.43058847269     | 
| sqrt(avgRoomArea)      | log(transError.mean.mean)        | -0.186656973377   | 0.430715106564    | 
| sqrt(perimeter)        | sqrt(rotError.numSamples.mean)   | 0.18435160164     | 0.43653108993     | 
| sqrt(perimeter)        | sqrt(transError.numSamples.mean) | 0.18435160164     | 0.43653108993     | 
| log(wallRatio)         | rotError.std.std                 | 0.184192406442    | 0.436934226449    | 
| numRooms               | transError.std.std               | 0.181783829724    | 0.443057408448    | 
| log(perimeter)         | log(rotError.mean.mean)          | -0.180827712419   | 0.445500450882    | 
| avgRoomPerimeter       | sqrt(transError.mean.std)        | -0.18051288683    | 0.446306415986    | 
| numRooms               | rotError.numSamples.mean         | 0.180383655694    | 0.446637471899    | 
| numRooms               | transError.numSamples.mean       | 0.180383655694    | 0.446637471899    | 
| sqrt(avgRoomArea)      | sqrt(transError.mean.mean)       | -0.179955420188   | 0.447735409845    | 
| sqrt(avgRoomWallRatio) | log(rotError.mean.std)           | -0.179781128435   | 0.448182671285    | 
| log(avgRoomWallRatio)  | log(rotError.std.mean)           | 0.178814098869    | 0.45066843628     | 
| numRooms               | rotError.mean.std                | 0.178173133142    | 0.452319970951    | 
| sqrt(numRooms)         | rotError.mean.std                | 0.178026229752    | 0.452698927007    | 
| log(numRooms)          | rotError.mean.std                | 0.176669418129    | 0.4562067291      | 
| perimeter              | log(rotError.numSamples.std)     | 0.176013328003    | 0.457907931379    | 
| perimeter              | log(transError.numSamples.std)   | 0.176013328003    | 0.457907931379    | 
| sqrt(avgRoomPerimeter) | transError.mean.std              | -0.175081199051   | 0.460330467497    | 
| sqrt(avgRoomArea)      | transError.mean.mean             | -0.17496115983    | 0.460642916146    | 
| log(avgRoomArea)       | transError.mean.std              | -0.172557642445   | 0.466921746523    | 
| log(avgRoomArea)       | sqrt(transError.mean.std)        | -0.171671994796   | 0.469246251622    | 
| avgRoomArea            | log(transError.mean.std)         | -0.168919341618   | 0.476508136484    | 
| sqrt(area)             | transError.mean.std              | 0.168300761581    | 0.478147738588    | 
| sqrt(avgRoomPerimeter) | sqrt(transError.mean.std)        | -0.167999460077   | 0.478947384574    | 
| sqrt(avgRoomPerimeter) | log(transError.mean.mean)        | -0.165051380897   | 0.486806572138    | 
| area                   | rotError.mean.mean               | -0.164501215835   | 0.488280252066    | 
| log(numRooms)          | rotError.numSamples.std          | 0.162457083523    | 0.493774886158    | 
| log(numRooms)          | transError.numSamples.std        | 0.162457083523    | 0.493774886158    | 
| sqrt(avgRoomArea)      | log(transError.mean.std)         | -0.162160175121   | 0.494575483306    | 
| sqrt(area)             | log(rotError.numSamples.std)     | 0.161245409084    | 0.497046079892    | 
| sqrt(area)             | log(transError.numSamples.std)   | 0.161245409084    | 0.497046079892    | 
| log(area)              | rotError.std.std                 | -0.161047715008   | 0.497580799637    | 
| sqrt(avgRoomPerimeter) | sqrt(transError.mean.mean)       | -0.158870501664   | 0.503488146715    | 
| avgRoomWallRatio       | log(rotError.mean.std)           | -0.158728557279   | 0.5038744499      | 
| avgRoomArea            | rotError.mean.std                | -0.158116265513   | 0.505542445062    | 
| log(perimeter)         | rotError.std.std                 | -0.155993741459   | 0.511345079744    | 
| sqrt(area)             | sqrt(rotError.mean.mean)         | -0.155915896761   | 0.511558496743    | 
| sqrt(avgRoomPerimeter) | transError.mean.mean             | -0.154044371187   | 0.516702178492    | 
| log(wallRatio)         | transError.std.std               | 0.152702595833    | 0.520404904932    | 
| log(avgRoomPerimeter)  | transError.mean.std              | -0.152490775513   | 0.520990578126    | 
| area                   | transError.std.std               | 0.149214894305    | 0.530087523496    | 
| log(avgRoomPerimeter)  | sqrt(transError.mean.std)        | -0.148466255276   | 0.532176748978    | 
| log(perimeter)         | sqrt(rotError.numSamples.std)    | 0.148385623594    | 0.532401994723    | 
| log(perimeter)         | sqrt(transError.numSamples.std)  | 0.148385623594    | 0.532401994723    | 
| log(area)              | transError.std.std               | 0.148040452112    | 0.533366734352    | 
| sqrt(area)             | transError.std.std               | 0.147130430293    | 0.535914070642    | 
| perimeter              | log(rotError.mean.std)           | -0.146877616892   | 0.536622738943    | 
| log(avgRoomArea)       | log(transError.mean.std)         | -0.146263830823   | 0.538345049925    | 
| numRooms               | rotError.std.std                 | -0.144874553286   | 0.542252756554    | 
| sqrt(avgRoomArea)      | rotError.mean.std                | -0.142958409773   | 0.54766351858     | 
| sqrt(perimeter)        | rotError.mean.std                | 0.142600549274    | 0.548676732647    | 
| area                   | rotError.numSamples.std          | -0.142566657182   | 0.54877273549     | 
| area                   | transError.numSamples.std        | -0.142566657182   | 0.54877273549     | 
| log(avgRoomArea)       | log(transError.mean.mean)        | -0.142250936808   | 0.549667409815    | 
| avgRoomPerimeter       | log(transError.mean.std)         | -0.141845359801   | 0.550817678954    | 
| perimeter              | sqrt(rotError.numSamples.mean)   | 0.140371054792    | 0.555008090458    | 
| perimeter              | sqrt(transError.numSamples.mean) | 0.140371054792    | 0.555008090458    | 
| avgRoomWallRatio       | transError.std.std               | -0.136158015008   | 0.567060577156    | 
| sqrt(area)             | rotError.numSamples.std          | -0.13564616251    | 0.5685326291      | 
| sqrt(area)             | transError.numSamples.std        | -0.13564616251    | 0.5685326291      | 
| log(avgRoomArea)       | sqrt(transError.mean.mean)       | -0.132545981916   | 0.577483985962    | 
| log(area)              | log(rotError.mean.mean)          | -0.132514496003   | 0.577575207429    | 
| sqrt(wallRatio)        | log(rotError.std.std)            | 0.131872337497    | 0.579437029659    | 
| sqrt(numRooms)         | rotError.numSamples.std          | 0.131633732844    | 0.580129475748    | 
| sqrt(numRooms)         | transError.numSamples.std        | 0.131633732844    | 0.580129475748    | 
| area                   | log(rotError.numSamples.std)     | 0.131097824585    | 0.581686006516    | 
| area                   | log(transError.numSamples.std)   | 0.131097824585    | 0.581686006516    | 
| numRooms               | rotError.mean.mean               | 0.130338813263    | 0.583893580719    | 
| sqrt(perimeter)        | rotError.mean.mean               | -0.12971059119    | 0.585723447654    | 
| sqrt(wallRatio)        | transError.std.std               | 0.129111342287    | 0.58747118532     | 
| log(avgRoomWallRatio)  | rotError.mean.mean               | -0.129073076063   | 0.587582865431    | 
| sqrt(avgRoomPerimeter) | log(transError.mean.std)         | -0.128000170352   | 0.590717790892    | 
| log(avgRoomArea)       | transError.mean.mean             | -0.125384215358   | 0.598390650871    | 
| log(perimeter)         | sqrt(rotError.mean.mean)         | -0.125052765694   | 0.599365767886    | 
| sqrt(wallRatio)        | sqrt(rotError.std.std)           | 0.123753007697    | 0.603195953605    | 
| numRooms               | sqrt(rotError.mean.std)          | 0.12279107057     | 0.606037092451    | 
| sqrt(wallRatio)        | rotError.std.std                 | 0.122401412599    | 0.607189525386    | 
| sqrt(numRooms)         | rotError.mean.mean               | 0.121669769672    | 0.609355807141    | 
| avgRoomPerimeter       | sqrt(transError.std.mean)        | -0.121252084633   | 0.610593914326    | 
| log(area)              | rotError.numSamples.std          | -0.120134654375   | 0.613911215312    | 
| log(area)              | transError.numSamples.std        | -0.120134654375   | 0.613911215312    | 
| log(avgRoomPerimeter)  | log(transError.mean.mean)        | -0.119844882936   | 0.614772639991    | 
| avgRoomPerimeter       | log(transError.std.mean)         | -0.119661401665   | 0.615318339364    | 
| sqrt(numRooms)         | sqrt(rotError.mean.std)          | 0.118934801105    | 0.617481260775    | 
| area                   | transError.mean.std              | 0.118849608948    | 0.61773505719     | 
| avgRoomPerimeter       | transError.std.mean              | -0.118821801612   | 0.617817907204    | 
| avgRoomPerimeter       | rotError.mean.std                | -0.118766994712   | 0.617981213542    | 
| log(wallRatio)         | sqrt(transError.std.std)         | 0.11875359938     | 0.6180211298      | 
| log(perimeter)         | sqrt(rotError.mean.std)          | 0.115132495914    | 0.628849006868    | 
| log(numRooms)          | rotError.mean.mean               | 0.114879345445    | 0.629608749626    | 
| log(avgRoomPerimeter)  | sqrt(transError.mean.mean)       | -0.114800358209   | 0.629845875614    | 
| log(numRooms)          | sqrt(rotError.mean.std)          | 0.114589030258    | 0.630480470367    | 
| area                   | log(rotError.mean.std)           | -0.112871686066   | 0.635646675258    | 
| log(avgRoomPerimeter)  | transError.mean.mean             | -0.111923402451   | 0.638506330647    | 
| avgRoomArea            | sqrt(rotError.mean.std)          | -0.111761061035   | 0.638996383745    | 
| log(avgRoomPerimeter)  | log(transError.mean.std)         | -0.111408119428   | 0.64006229039     | 
| sqrt(area)             | rotError.mean.mean               | -0.110631188977   | 0.64241106176     | 
| sqrt(avgRoomWallRatio) | rotError.mean.mean               | -0.11022456276    | 0.643641656464    | 
| avgRoomWallRatio       | sqrt(transError.std.std)         | -0.106712599545   | 0.654306999067    | 
| sqrt(avgRoomArea)      | sqrt(rotError.mean.std)          | -0.104792078515   | 0.660166911586    | 
| sqrt(avgRoomPerimeter) | rotError.mean.std                | -0.102591513208   | 0.666904773174    | 
| sqrt(wallRatio)        | sqrt(transError.std.std)         | 0.10216707402     | 0.668207202733    | 
| log(avgRoomArea)       | rotError.mean.std                | -0.102156577016   | 0.668239425316    | 
| log(perimeter)         | rotError.numSamples.mean         | 0.101698771996    | 0.669645289179    | 
| log(perimeter)         | transError.numSamples.mean       | 0.101698771996    | 0.669645289179    | 
| numRooms               | rotError.numSamples.std          | 0.10119892905     | 0.671181455174    | 
| numRooms               | transError.numSamples.std        | 0.10119892905     | 0.671181455174    | 
| sqrt(perimeter)        | sqrt(rotError.numSamples.std)    | 0.100886902539    | 0.672141042841    | 
| sqrt(perimeter)        | sqrt(transError.numSamples.std)  | 0.100886902539    | 0.672141042841    | 
| sqrt(avgRoomPerimeter) | sqrt(transError.std.std)         | 0.100297787896    | 0.673954101303    | 
| log(avgRoomPerimeter)  | sqrt(transError.std.std)         | 0.0971322239339   | 0.683725881184    | 
| avgRoomPerimeter       | sqrt(transError.std.std)         | 0.0969541836876   | 0.684276931601    | 
| log(avgRoomPerimeter)  | log(rotError.std.mean)           | -0.09689980335    | 0.684445274234    | 
| log(avgRoomPerimeter)  | log(rotError.std.std)            | -0.0965718123207  | 0.685460924095    | 
| avgRoomArea            | sqrt(transError.std.std)         | 0.0960224331238   | 0.68716328323     | 
| wallRatio              | rotError.std.mean                | -0.0957169582     | 0.688110485275    | 
| avgRoomWallRatio       | rotError.mean.mean               | -0.0942876858935  | 0.692548227135    | 
| log(area)              | sqrt(rotError.mean.mean)         | -0.0930269357165  | 0.696470752313    | 
| sqrt(avgRoomArea)      | sqrt(transError.std.std)         | 0.0915335909653   | 0.701126548531    | 
| perimeter              | rotError.mean.std                | 0.0909653799581   | 0.70290076608     | 
| avgRoomWallRatio       | log(transError.std.std)          | -0.0900916955023  | 0.705631697781    | 
| log(avgRoomWallRatio)  | sqrt(rotError.mean.mean)         | -0.089460782728   | 0.707605941562    | 
| wallRatio              | transError.std.std               | 0.088476087345    | 0.710690826108    | 
| log(avgRoomWallRatio)  | rotError.std.std                 | -0.0878466063039  | 0.712665159245    | 
| log(wallRatio)         | log(transError.std.std)          | 0.0873499014102   | 0.714224290894    | 
| sqrt(perimeter)        | log(rotError.mean.std)           | -0.0865845261545  | 0.716628899203    | 
| numRooms               | sqrt(rotError.mean.mean)         | 0.0863517358951   | 0.717360775838    | 
| log(area)              | sqrt(rotError.numSamples.mean)   | 0.0830997851563   | 0.727609227824    | 
| log(area)              | sqrt(transError.numSamples.mean) | 0.0830997851563   | 0.727609227824    | 
| log(wallRatio)         | log(rotError.std.mean)           | 0.082667347989    | 0.728975447106    | 
| log(area)              | rotError.mean.std                | 0.0825251769192   | 0.729424787014    | 
| area                   | rotError.numSamples.mean         | -0.0823358075373  | 0.730023431816    | 
| area                   | transError.numSamples.mean       | -0.0823358075373  | 0.730023431816    | 
| avgRoomPerimeter       | sqrt(rotError.mean.std)          | -0.0809144078592  | 0.734521616806    | 
| sqrt(numRooms)         | sqrt(rotError.mean.mean)         | 0.0808573976231   | 0.734702207187    | 
| log(avgRoomArea)       | sqrt(transError.std.std)         | 0.0807786483775   | 0.734951681919    | 
| wallRatio              | sqrt(rotError.std.mean)          | -0.0800276416055  | 0.737332124871    | 
| sqrt(wallRatio)        | log(transError.std.std)          | 0.0798442101009   | 0.737913893037    | 
| sqrt(avgRoomPerimeter) | log(rotError.std.std)            | -0.078411208754   | 0.742463475968    | 
| log(numRooms)          | sqrt(rotError.mean.mean)         | 0.0775539873417   | 0.745188982934    | 
| sqrt(avgRoomPerimeter) | transError.std.mean              | -0.0766646183603  | 0.748019786056    | 
| sqrt(avgRoomPerimeter) | sqrt(transError.std.mean)        | -0.0765327233786  | 0.748439864583    | 
| sqrt(avgRoomPerimeter) | log(rotError.std.mean)           | -0.0764952886486  | 0.748559104653    | 
| log(avgRoomArea)       | sqrt(rotError.mean.std)          | -0.0762573654568  | 0.749317084827    | 
| log(avgRoomPerimeter)  | rotError.mean.std                | -0.0757300114847  | 0.75099792716     | 
| sqrt(area)             | rotError.numSamples.mean         | -0.0756381178627  | 0.751290931672    | 
| sqrt(area)             | transError.numSamples.mean       | -0.0756381178627  | 0.751290931672    | 
| log(perimeter)         | rotError.numSamples.std          | 0.0738657605226   | 0.756948494047    | 
| log(perimeter)         | transError.numSamples.std        | 0.0738657605226   | 0.756948494047    | 
| log(avgRoomArea)       | log(rotError.std.std)            | -0.0737587632925  | 0.757290425582    | 
| sqrt(avgRoomPerimeter) | log(transError.std.mean)         | -0.0731340070306  | 0.759287826988    | 
| log(avgRoomWallRatio)  | sqrt(rotError.std.std)           | -0.0724352194943  | 0.761523652374    | 
| sqrt(area)             | log(rotError.mean.std)           | -0.071357443354   | 0.764975645961    | 
| log(avgRoomWallRatio)  | log(rotError.std.std)            | -0.0713216693794  | 0.765090299492    | 
| log(perimeter)         | rotError.mean.mean               | -0.0694696689717  | 0.771032229613    | 
| log(avgRoomArea)       | log(rotError.std.mean)           | -0.069410507668   | 0.771222246266    | 
| wallRatio              | sqrt(transError.std.std)         | 0.0692487421471   | 0.771741875288    | 
| sqrt(avgRoomPerimeter) | sqrt(rotError.mean.std)          | -0.0686684078576  | 0.773606814663    | 
| sqrt(avgRoomWallRatio) | sqrt(rotError.mean.mean)         | -0.0672274502663  | 0.778242566739    | 
| sqrt(avgRoomArea)      | log(rotError.std.std)            | -0.066274794384   | 0.781311362756    | 
| avgRoomArea            | transError.std.mean              | -0.0656192014566  | 0.78342504029     | 
| sqrt(area)             | sqrt(rotError.numSamples.mean)   | 0.0651172251219   | 0.785044435942    | 
| sqrt(area)             | sqrt(transError.numSamples.mean) | 0.0651172251219   | 0.785044435942    | 
| avgRoomArea            | sqrt(transError.std.mean)        | -0.0648781334489  | 0.785816054697    | 
| sqrt(avgRoomArea)      | log(rotError.std.mean)           | -0.0641018742034  | 0.788322592841    | 
| sqrt(perimeter)        | rotError.numSamples.mean         | 0.0633547243878   | 0.790737030293    | 
| sqrt(perimeter)        | transError.numSamples.mean       | 0.0633547243878   | 0.790737030293    | 
| sqrt(perimeter)        | sqrt(rotError.mean.std)          | 0.0628702978745   | 0.792303452122    | 
| log(area)              | rotError.numSamples.mean         | -0.0625567221093  | 0.79331782697     | 
| log(area)              | transError.numSamples.mean       | -0.0625567221093  | 0.79331782697     | 
| avgRoomArea            | log(transError.std.mean)         | -0.0605112741587  | 0.79994234726     | 
| wallRatio              | log(rotError.std.mean)           | -0.058064586689   | 0.807883623492    | 
| wallRatio              | log(transError.std.std)          | 0.0565532042373   | 0.812798262696    | 
| log(wallRatio)         | sqrt(rotError.std.mean)          | 0.0551668878433   | 0.817312155337    | 
| wallRatio              | log(rotError.std.std)            | 0.055077607161    | 0.817603047664    | 
| area                   | sqrt(rotError.numSamples.std)    | -0.0540541110999  | 0.820939410917    | 
| area                   | sqrt(transError.numSamples.std)  | -0.0540541110999  | 0.820939410917    | 
| avgRoomWallRatio       | sqrt(rotError.mean.mean)         | -0.0530051280018  | 0.824361930499    | 
| log(area)              | rotError.mean.mean               | -0.0526380091796  | 0.825560454512    | 
| perimeter              | sqrt(rotError.numSamples.std)    | 0.0519880437998   | 0.82768329081     | 
| perimeter              | sqrt(transError.numSamples.std)  | 0.0519880437998   | 0.82768329081     | 
| sqrt(avgRoomWallRatio) | rotError.std.std                 | -0.0519707225388  | 0.827739879173    | 
| log(area)              | sqrt(rotError.mean.std)          | 0.0502586998432   | 0.833337028058    | 
| wallRatio              | rotError.std.std                 | 0.0491083612149   | 0.837102210139    | 
| area                   | sqrt(rotError.numSamples.mean)   | 0.0485451849867   | 0.838946795777    | 
| area                   | sqrt(transError.numSamples.mean) | 0.0485451849867   | 0.838946795777    | 
| log(avgRoomPerimeter)  | sqrt(rotError.mean.std)          | -0.0472966311098  | 0.843039088156    | 
| wallRatio              | sqrt(rotError.std.std)           | 0.0468369898997   | 0.844546601665    | 
| log(avgRoomWallRatio)  | log(rotError.mean.mean)          | -0.0460436510357  | 0.84714978553     | 
| avgRoomPerimeter       | log(rotError.std.std)            | -0.0454369547033  | 0.849141569475    | 
| avgRoomPerimeter       | log(rotError.std.mean)           | -0.0452337978739  | 0.849808730663    | 
| log(avgRoomPerimeter)  | sqrt(rotError.std.mean)          | -0.0439399284618  | 0.854060049312    | 
| avgRoomArea            | rotError.std.mean                | 0.0427100396132   | 0.85810473978     | 
| sqrt(area)             | rotError.mean.std                | 0.0419065022258   | 0.860749149894    | 
| numRooms               | log(rotError.mean.mean)          | 0.0405491835164   | 0.865219261256    | 
| avgRoomWallRatio       | log(rotError.std.std)            | 0.0403833209665   | 0.865765776003    | 
| log(avgRoomPerimeter)  | transError.std.mean              | -0.040056904191   | 0.866841485764    | 
| log(numRooms)          | log(rotError.mean.mean)          | 0.0390347590192   | 0.870211425381    | 
| sqrt(numRooms)         | log(rotError.mean.mean)          | 0.0385596995831   | 0.871778399398    | 
| avgRoomArea            | log(rotError.std.mean)           | -0.0384936554121  | 0.871996281319    | 
| sqrt(avgRoomArea)      | transError.std.mean              | -0.0381582137089  | 0.873103051389    | 
| log(avgRoomPerimeter)  | sqrt(transError.std.mean)        | -0.0377256459297  | 0.874530618059    | 
| avgRoomArea            | rotError.std.std                 | 0.0366468379041   | 0.878092533897    | 
| sqrt(avgRoomArea)      | log(rotError.mean.std)           | -0.0366299451806  | 0.87814832696     | 
| sqrt(area)             | sqrt(rotError.numSamples.std)    | -0.0363183347671  | 0.879177608636    | 
| sqrt(area)             | sqrt(transError.numSamples.std)  | -0.0363183347671  | 0.879177608636    | 
| log(avgRoomArea)       | rotError.std.mean                | 0.0358941840146   | 0.8805789224      | 
| sqrt(avgRoomArea)      | sqrt(transError.std.mean)        | -0.0356567626916  | 0.881363466968    | 
| sqrt(perimeter)        | rotError.numSamples.std          | 0.0351293264875   | 0.883106728129    | 
| sqrt(perimeter)        | transError.numSamples.std        | 0.0351293264875   | 0.883106728129    | 
| area                   | sqrt(rotError.mean.std)          | -0.034047147767   | 0.886685114024    | 
| avgRoomPerimeter       | rotError.std.std                 | 0.0337244597872   | 0.887752542004    | 
| sqrt(wallRatio)        | rotError.std.mean                | -0.0335534758817  | 0.888318219659    | 
| avgRoomArea            | log(rotError.std.std)            | -0.0331047541765  | 0.889803002685    | 
| log(avgRoomPerimeter)  | log(transError.std.mean)         | -0.0329693798961  | 0.890251014579    | 
| log(avgRoomArea)       | log(rotError.mean.std)           | -0.0314977493443  | 0.895123314038    | 
| sqrt(avgRoomArea)      | rotError.std.mean                | 0.0311010268257   | 0.896437415862    | 
| log(wallRatio)         | rotError.std.mean                | 0.0304904947036   | 0.898460245837    | 
| sqrt(avgRoomPerimeter) | sqrt(rotError.std.mean)          | -0.0301248011083  | 0.899672160403    | 
| sqrt(avgRoomArea)      | log(transError.std.mean)         | -0.0300980804485  | 0.899760721521    | 
| log(avgRoomArea)       | rotError.std.std                 | 0.0298394044881   | 0.900618118165    | 
| avgRoomArea            | log(rotError.mean.std)           | -0.0288613874665  | 0.903860763261    | 
| log(avgRoomArea)       | transError.std.std               | -0.0271808529512  | 0.909436022776    | 
| log(avgRoomPerimeter)  | sqrt(rotError.std.std)           | -0.0266594316147  | 0.911166705667    | 
| perimeter              | rotError.numSamples.mean         | 0.0263232855457   | 0.912282634273    | 
| perimeter              | transError.numSamples.mean       | 0.0263232855457   | 0.912282634273    | 
| log(area)              | log(rotError.mean.std)           | -0.0261903862938  | 0.91272387333     | 
| avgRoomPerimeter       | rotError.std.mean                | 0.0258516596729   | 0.913848591143    | 
| log(perimeter)         | log(rotError.mean.std)           | -0.0242596360493  | 0.919136871639    | 
| sqrt(avgRoomWallRatio) | sqrt(rotError.std.std)           | -0.0240952541499  | 0.919683094659    | 
| sqrt(avgRoomPerimeter) | rotError.std.std                 | 0.0219950247811   | 0.926664893808    | 
| log(avgRoomPerimeter)  | rotError.std.std                 | 0.0213087589539   | 0.928947392831    | 
| sqrt(avgRoomArea)      | rotError.std.std                 | 0.0210230381321   | 0.929897850023    | 
| sqrt(avgRoomWallRatio) | log(rotError.mean.mean)          | -0.02025837149    | 0.932441978205    | 
| avgRoomWallRatio       | sqrt(rotError.std.std)           | 0.0197623208877   | 0.9340927308      | 
| wallRatio              | log(transError.std.mean)         | 0.0191939159234   | 0.935984581658    | 
| avgRoomWallRatio       | rotError.std.std                 | -0.0179393361652  | 0.940161418156    | 
| sqrt(avgRoomPerimeter) | sqrt(rotError.std.std)           | -0.0172886059826  | 0.94232847485     | 
| wallRatio              | sqrt(transError.std.mean)        | 0.0155156552218   | 0.948234679264    | 
| log(numRooms)          | log(rotError.mean.std)           | -0.0145798829078  | 0.951353070999    | 
| log(avgRoomArea)       | sqrt(rotError.std.mean)          | -0.0145366065294  | 0.951497303124    | 
| sqrt(avgRoomArea)      | sqrt(rotError.std.mean)          | -0.0142759216314  | 0.952366148004    | 
| log(area)              | sqrt(rotError.numSamples.std)    | -0.0142739160647  | 0.952372832622    | 
| log(area)              | sqrt(transError.numSamples.std)  | -0.0142739160647  | 0.952372832622    | 
| sqrt(avgRoomArea)      | sqrt(rotError.std.std)           | -0.0141848526487  | 0.95266968692     | 
| sqrt(wallRatio)        | log(rotError.std.mean)           | 0.0138967963073   | 0.953629838798    | 
| sqrt(avgRoomWallRatio) | log(rotError.std.std)            | -0.0129808521206  | 0.956683274461    | 
| sqrt(numRooms)         | log(rotError.mean.std)           | -0.01269785054    | 0.957626821562    | 
| log(avgRoomArea)       | sqrt(rotError.std.std)           | -0.0124431958468  | 0.958475904568    | 
| sqrt(avgRoomPerimeter) | rotError.std.mean                | 0.0122277653804   | 0.959194237759    | 
| sqrt(wallRatio)        | sqrt(rotError.std.mean)          | -0.0121777393842  | 0.959361049221    | 
| log(wallRatio)         | log(transError.std.mean)         | -0.011305221299   | 0.962270712541    | 
| wallRatio              | transError.std.mean              | 0.0102409407429   | 0.965820481468    | 
| numRooms               | log(rotError.mean.std)           | -0.0101068633828  | 0.966267724249    | 
| sqrt(wallRatio)        | transError.std.mean              | 0.00944135475275  | 0.968487807033    | 
| avgRoomArea            | sqrt(rotError.std.std)           | 0.00926734519952  | 0.969068326233    | 
| avgRoomPerimeter       | log(rotError.mean.std)           | -0.00917821346277 | 0.969365687476    | 
| sqrt(wallRatio)        | sqrt(transError.std.mean)        | 0.00912522391368  | 0.969542473024    | 
| sqrt(avgRoomArea)      | transError.std.std               | -0.0090529553245  | 0.969783580168    | 
| log(avgRoomArea)       | transError.std.mean              | -0.00896955922308 | 0.970061814774    | 
| avgRoomWallRatio       | log(rotError.mean.mean)          | -0.00792341055254 | 0.973552355812    | 
| log(avgRoomPerimeter)  | transError.std.std               | -0.0078251130661  | 0.973880356321    | 
| sqrt(area)             | sqrt(rotError.mean.std)          | 0.00775371833964  | 0.974118589835    | 
| avgRoomPerimeter       | sqrt(rotError.std.mean)          | -0.00740909338996 | 0.97526858103     | 
| avgRoomPerimeter       | transError.std.std               | 0.00725202965703  | 0.975792708279    | 
| perimeter              | sqrt(rotError.mean.std)          | 0.00710083207082  | 0.976297269014    | 
| sqrt(wallRatio)        | log(transError.std.mean)         | 0.00673803796269  | 0.977507982483    | 
| log(avgRoomPerimeter)  | log(rotError.mean.std)           | 0.00619746843116  | 0.979312053689    | 
| log(avgRoomPerimeter)  | rotError.std.mean                | 0.00552034125316  | 0.98157200137     | 
| avgRoomPerimeter       | sqrt(rotError.std.std)           | 0.00489044417276  | 0.98367443781     | 
| log(avgRoomArea)       | sqrt(transError.std.mean)        | -0.00471306467777 | 0.984266504781    | 
| avgRoomArea            | transError.std.std               | 0.00466064312801  | 0.984441481824    | 
| avgRoomArea            | sqrt(rotError.std.mean)          | 0.00435791445858  | 0.985451968093    | 
| sqrt(avgRoomPerimeter) | log(rotError.mean.std)           | -0.00435751369724 | 0.985453305819    | 
| log(wallRatio)         | sqrt(transError.std.mean)        | -0.00306121835333 | 0.989780468341    | 
| log(wallRatio)         | transError.std.mean              | 0.00285498700446  | 0.990468917392    | 
| perimeter              | rotError.numSamples.std          | -0.00263890127042 | 0.991190269663    | 
| perimeter              | transError.numSamples.std        | -0.00263890127042 | 0.991190269663    | 
| sqrt(avgRoomPerimeter) | transError.std.std               | 0.00188226669816  | 0.993716167601    | 
| log(avgRoomArea)       | log(transError.std.mean)         | 0.00162444767353  | 0.994576867592    | 
| area                   | rotError.mean.std                | 0.00103143881314  | 0.996556581761    | 