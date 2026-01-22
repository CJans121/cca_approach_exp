// Scoped namespaces
using namespace affordance_util;
using namespace cc_affordance_planner;

// Affordance info
affordance_info_from_.method = PoseSpecificationMethod::FROM_FRAME_NAME;
affordance_info_from_.frame_name = AFF_FRAME_NAME_;
affordance_info_from_.post_transform = AFF_POST_TRANSFORM_;
affordance_info_from_.axis_in_final_pose = AFF_AXIS_IN_FINAL_POSE_;

// Canonical (affordative) pose info
canonical_pose_from_.method = PoseSpecificationMethod::FROM_FRAME_NAME;
canonical_pose_from_.frame_name = CAN_FRAME_NAME_;
canonical_pose_from_.post_transform = CAN_POST_TRANSFORM_;

// ...

switch (demo_task) {
    case DemoTask::APPROACH:
        // Housekeeping
        req->task_description = TaskDescription(PlanningType::APPROACH);
        req->task_description.gripper_goal_type = GripperGoalType::CONTINUOUS;

        // Affordance info
        req->task_description.affordance_info.type = AFFORDANCE_TYPE_;
        req->task_description.affordance_info_from = affordance_info_from_;

        // Canonical pose info
        req->task_description.canonical_pose_from = canonical_pose_from_;

        // Goals
        req->task_description.goal.affordance = APPROACH_AFFORDANCE_GOAL_;
        req->task_description.goal.gripper = GRIPPER_APPROACH_GOAL_; 

        break;

    case DemoTask::AFFORDANCE:
        // Housekeeping
        req->task_description = TaskDescription(PlanningType::AFFORDANCE);
        req->task_description.gripper_goal_type = GripperGoalType::CONSTANT;

        // Affordance info
        req->task_description.affordance_info.type = AFFORDANCE_TYPE_;
        req->task_description.affordance_info_from = affordance_info_from_;

        // Goals
        req->task_description.goal.affordance = AFF_AFFORDANCE_GOAL_;
        req->task_description.goal.gripper = GRIPPER_AFFORDANCE_GOAL_;

        break;
     // ...
}


                                                                                                     
