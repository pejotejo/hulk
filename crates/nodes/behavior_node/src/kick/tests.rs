use std::time::{Duration, UNIX_EPOCH};

use ::geometry::rectangle::Rectangle;
use hsl_network_messages::PlayerNumber;
use linear_algebra::{IntoTransform, point};
use ros_z::time::Time;
use types::{
    ball_position::BallPosition,
    fall_detection::{FallDetection, Posture},
    field_dimensions::{FieldDimensions, Side},
    obstacles::Obstacle,
    primary_state::PrimaryState,
    rule_obstacles::RuleObstacle,
    world_state::BallState,
};

use super::*;
use crate::{motion_assembler::assemble_motion_command, node::LastBall, tree::create_tree};

fn blackboard(robot_x: f32) -> Blackboard {
    let mut blackboard = Blackboard {
        field_dimensions: FieldDimensions::SPL_2025,
        player_number: PlayerNumber::Three,
        head_yaw: 0.0,
        parameters: json5::from_str(include_str!(
            "../../../../../etc/parameters/base/behavior_node.json5"
        ))
        .unwrap(),
        walking_velocity_limits: Default::default(),
        search_cell_size: None,
        world_state: Default::default(),
        controller_input: None,
        remote_control_enabled: false,
        path_obstacles_output: Vec::new(),
        time_since_last_switch: Duration::ZERO,
        direction_difference: 0.0,
        voronoi_inputs: Vec::new(),
        ball: None,
        visual_kick_ball_position: None,
        last_ball: None,
        last_close_enough_to_kick: false,
        ball_action: None,
        last_ball_action: None,
        kick_target: None,
        last_kick_target: None,
        last_motion_command: None,
        last_motion_switch_time: Time::zero(),
        last_motion_type: None,
        last_sent_game_controller_return_message_time: None,
        last_sent_hsl_message_time: None,
        last_closest_to_ball: false,
        closest_to_ball_entered_area_since: None,
        closest_to_ball_left_area_since: None,
        is_injected_motion_command: false,
        walk_position: None,
        body_motion: None,
        head_motion: None,
        voronoi_map: None,
    };
    blackboard.parameters.control.is_simple = true;
    blackboard.world_state.robot.primary_state = PrimaryState::Playing;
    blackboard.world_state.robot.ground_to_field =
        Some(nalgebra::Isometry2::translation(robot_x, 0.0).framed_transform());
    blackboard.world_state.now = Time::from_nanos(10_000_000_000);
    blackboard.world_state.fall_detection = Some(FallDetection {
        time: blackboard.world_state.now,
        valid_until: blackboard.world_state.now + Duration::from_secs(1),
        posture: Posture::Upright,
    });
    set_ball(&mut blackboard, point![0.8, 0.0]);
    blackboard
}

fn set_ball(blackboard: &mut Blackboard, position: Point2<Ground>) {
    let ground_to_field = blackboard.world_state.robot.ground_to_field.unwrap();
    let ball = LastBall {
        position: ground_to_field * position,
        velocity: Vector2::zeros(),
        age: Time::zero(),
        field_side: Side::Left,
        source: Default::default(),
    };
    blackboard.ball = Some(ball.clone());
    blackboard.last_ball = Some(ball.clone());
    blackboard.visual_kick_ball_position = Some(BallPosition {
        position,
        velocity: Vector2::zeros(),
        last_seen: blackboard.world_state.now,
    });
    blackboard.world_state.ball = Some(BallState {
        ball_in_ground: position,
        ball_in_field: ball.position,
        ball_in_ground_velocity: Vector2::zeros(),
        last_seen_ball: UNIX_EPOCH,
        field_side: Side::Left,
        source: Default::default(),
    });
}

fn tick(board: &mut Blackboard) -> MotionCommand {
    board.body_motion = None;
    board.kick_target = None;
    let (status, _) = create_tree().tick_with_trace(board);
    let command = assemble_motion_command(board, status).unwrap();
    board.last_motion_type = Some(match command {
        MotionCommand::Kick { .. } => MotionType::Kick,
        MotionCommand::Walk { .. } => MotionType::Walk,
        MotionCommand::Stand { .. } => MotionType::Stand,
        _ => panic!("{command:?}"),
    });
    board.last_motion_command = Some(command.clone());
    command
}

#[test]
fn approach_and_kick_keep_the_open_side_until_blocked() {
    let mut board = blackboard(0.0);
    set_ball(&mut board, point![2.0, 0.0]);
    board.world_state.obstacles = vec![Obstacle::robot(point![3.5, -0.02], 0.1, 0.1)];
    assert!(
        matches!(tick(&mut board), MotionCommand::Walk { target_orientation, .. } if target_orientation.angle() > 0.0)
    );
    board.world_state.robot.ground_to_field =
        Some(nalgebra::Isometry2::translation(1.2, 0.0).framed_transform());
    set_ball(&mut board, point![0.8, 0.0]);
    board.world_state.obstacles[0].position = point![2.3, 0.02];
    assert!(
        matches!(tick(&mut board), MotionCommand::Kick { kick_direction, strong: true, .. } if kick_direction.angle() > 0.0)
    );
    let target = board.last_kick_target;
    board.parameters.kicking.allow_strong_kicks = false;
    board.world_state.obstacles.clear();
    assert!(matches!(
        tick(&mut board),
        MotionCommand::Kick { strong: true, .. }
    ));
    assert_eq!(board.last_kick_target, target);
    board.world_state.obstacles = vec![Obstacle::robot(point![2.3, 0.0], 1.0, 1.0)];
    assert!(matches!(tick(&mut board), MotionCommand::Stand { .. }));
}

#[test]
fn urgent_kicks_use_visible_space_and_require_a_fresh_reachable_ball() {
    let mut board = blackboard(2.0);
    board.parameters.kicking.quick = false;
    board.world_state.obstacles = vec![Obstacle::robot(point![2.0, -0.1], 0.1, 0.1)];
    let visual = board.visual_kick_ball_position.take().unwrap();
    assert!(!matches!(tick(&mut board), MotionCommand::Kick { .. }));
    board.visual_kick_ball_position = Some(BallPosition {
        last_seen: Time::zero(),
        ..visual
    });
    assert!(!matches!(tick(&mut board), MotionCommand::Kick { .. }));
    board.visual_kick_ball_position = Some(visual);
    assert!(
        matches!(tick(&mut board), MotionCommand::Kick { quick: true, strong: false, kick_direction, .. } if kick_direction.angle() > 0.0)
    );
    set_ball(&mut board, point![2.0, 0.0]);
    board.world_state.rule_obstacles = vec![RuleObstacle::Rectangle(Rectangle {
        min: point![2.5, -2.0],
        max: point![6.0, 2.0],
    })];
    assert!(matches!(tick(&mut board), MotionCommand::Stand { .. }));
}

#[test]
fn interception_does_not_commit_a_shot() {
    let mut board = blackboard(1.0);
    let velocity = vector![-1.2, 1.2];
    board.ball.as_mut().unwrap().velocity =
        board.world_state.robot.ground_to_field.unwrap() * velocity;
    board
        .world_state
        .ball
        .as_mut()
        .unwrap()
        .ball_in_ground_velocity = velocity;
    assert!(matches!(
        tick(&mut board),
        MotionCommand::Kick { strong: false, .. }
    ));
    assert_eq!(board.ball_action, Some(BallAction::Intercept));
    assert_eq!(board.last_kick_target, None);
    board.ball.as_mut().unwrap().velocity = Vector2::zeros();
    assert!(matches!(tick(&mut board), MotionCommand::Stand { .. }));
}
