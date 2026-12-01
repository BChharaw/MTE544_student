
from mapUtilities import *
from a_star import *

POINT_PLANNER=0; TRAJECTORY_PLANNER=1

class planner:
    def __init__(self, type_, mapName="room", heuristic=EUCLIDEAN):

        self.type=type_
        self.mapName=mapName
        self.heuristic=heuristic
        self.pathCount=0

    
    def plan(self, startPose, endPose):
        
        if self.type==POINT_PLANNER:
            return self.point_planner(endPose)
        
        elif self.type==TRAJECTORY_PLANNER:
            self.costMap=None
            self.initTrajectoryPlanner()
            return self.trajectory_planner(startPose, endPose)


    def point_planner(self, endPose):
        return endPose

    def initTrajectoryPlanner(self):


        # through lots of testing in lab laser_sig of 0.55 was found to be the best
        self.m_utilites=mapManipulator(laser_sig=0.55)
            
        self.costMap=self.m_utilites.make_likelihood_field()
        

    def trajectory_planner(self, startPoseCart, endPoseCart):


        # This is to convert the cartesian coordinates into the 
        # the pixel coordinates of the map image, remmember,
        # the cost-map is in pixels. You can by the way, convert the pixels
        # to the cartesian coordinates and work by that index, the a_star finds
        # the path regardless. 
        startPose=self.m_utilites.position_2_cell(startPoseCart)
        endPose=self.m_utilites.position_2_cell(endPoseCart)
        
        # Run search on the cost map to get the path
        path = search(self.costMap, startPose, endPose, self.heuristic)
        # added check if no path is found
        if path is None:
            print("no path found")
            return None

        # Convert every cell on the path back into cartesian
        Path = list(map(self.m_utilites.cell_2_position, path))
        # save the path
        np.savetxt(f"path_{self.heuristic}_{self.pathCount}.csv", Path, delimiter=",", header="x,y", comments="")
        self.pathCount+=1

        # Return the path as a list
        return [list(point) for point in Path]




if __name__=="__main__":

    m_utilites=mapManipulator()
    
    map_likelihood=m_utilites.make_likelihood_field()

    # you can use this part of the code to test your 
    # search algorithm regardless of the ros2 hassles
    
