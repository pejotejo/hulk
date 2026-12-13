mod geometry;
pub mod strategy;

#[cfg(test)]
mod tests;

use ::geometry::Distance;
use coordinate_systems::{Field, Ground};
use linear_algebra::{Isometry2, Orientation2, Point2, Vector2, vector};
use types::{
    behavior_tree::Status,
    field_dimensions::Half,
    motion_command::{BodyMotion, HeadMotion, ImageRegion, MotionCommand},
    motion_type::MotionType,
};

use crate::{
    action,
    actions::stand,
    behavior_tree::Node,
    condition,
    conditions::{
        has_more_than_unpenalized_players, hulks_is_kicking_team, is_ball_interception_candidate,
        is_kickoff,
    },
    negation,
    node::Blackboard,
    selection, sequence,
    substates::is_in_sub_state,
    subtree,
    switch_motion_type::{is_allowed_to_switch, is_last_motion_type, switch_motion_type},
    walk::walk_to_ball,
};

use self::{
    geometry::{goal_mouth, reachable_openings},
    strategy::{BallAction, QuickKickReason},
};

pub fn kick_subtree() -> Node<Blackboard> {
    switch_motion_type(
        MotionType::Kick,
        selection!(
            sequence!(
                condition!(is_kickoff),
                negation!(condition!(is_in_sub_state)),
                condition!(hulks_is_kicking_team),
                condition!(has_more_than_unpenalized_players, 2),
                action!(kickoff_kick)
            ),
            sequence!(
                action!(kick),
                action!(select_kick_target),
                subtree!(kick_strength_subtree)
            )
        ),
        subtree!(kick_alternatives_subtree),
    )
}

pub fn kick_alternatives_subtree() -> Node<Blackboard> {
    selection!(
        sequence!(
            condition!(is_last_motion_type, MotionType::Walk),
            action!(walk_to_ball)
        ),
        action!(stand)
    )
}

pub fn kick(blackboard: &mut Blackboard) -> Status {
    blackboard.kick_target = None;
    if let Some(ground_to_field) = &blackboard.world_state.robot.ground_to_field
        && let Some(ball_in_ground) = kick_ball_position_in_ground(blackboard, ground_to_field)
    {
        blackboard.body_motion = Some(BodyMotion::Kick {
            ball_position: ball_in_ground,
            ball_velocity: blackboard
                .world_state
                .ball
                .map_or(Vector2::zeros(), |ball| ball.ball_in_ground_velocity),
            target_speed: blackboard.parameters.kicking.target_speed,
            soft: blackboard.parameters.kicking.soft,
            quick: blackboard.parameters.kicking.quick,
            kick_direction: Default::default(),
            strong: false,
        });
        if blackboard.last_motion_type == Some(MotionType::Kick) {
            use_last_kick_settings(blackboard);
        }
        blackboard.head_motion = Some(HeadMotion::LookAt {
            target: ball_in_ground,
            height_above_ground: blackboard.field_dimensions.ball_radius,
            image_region_target: ImageRegion::Center,
        });

        Status::Success
    } else {
        Status::Failure
    }
}

fn select_kick_target(board: &mut Blackboard) -> Status {
    if board.last_motion_type == Some(MotionType::Kick) {
        return continue_kick(board);
    }
    let center = goal_mouth(&board.field_dimensions, Half::Opponent).center();
    let Some(BallAction::Shoot { opening, urgent }) = board.ball_action else {
        return if board.ball_action.is_some() {
            quick_kick(board, center)
        } else {
            apply_kick_target(board, center)
        };
    };
    let Some(ball) = execution_ball(board) else {
        return Status::Failure;
    };
    let best = reachable_openings(board, ball, opening).max_by(|(_, a), (_, b)| a.total_cmp(b));
    let Some((refined, _)) = best else {
        board.ball_action = Some(BallAction::QuickKick {
            reason: QuickKickReason::NoUsablePlan,
        });
        return quick_kick(board, center);
    };
    if urgent {
        return quick_kick(board, refined.center());
    }
    if is_ball_interception_candidate(board) && intercept(board) == Status::Success {
        board.ball_action = Some(BallAction::Intercept);
        board.last_kick_target = None;
        return Status::Success;
    }
    apply_kick_target(board, refined.center())
}

fn quick_kick(board: &mut Blackboard, target: Point2<Field>) -> Status {
    if let Some(BodyMotion::Kick { quick, .. }) = &mut board.body_motion {
        *quick = true;
    }
    apply_kick_target(board, target)
}

fn execution_ball(board: &Blackboard) -> Option<Point2<Field>> {
    let BodyMotion::Kick { ball_position, .. } = board.body_motion.as_ref()? else {
        return None;
    };
    Some(board.world_state.robot.ground_to_field? * *ball_position)
}

pub(crate) fn continue_kick(board: &mut Blackboard) -> Status {
    if board.last_ball_action == Some(BallAction::Intercept) {
        if is_ball_interception_candidate(board) && intercept(board) == Status::Success {
            return Status::Success;
        }
        if !is_allowed_to_switch(board) {
            return Status::Success;
        }
        board.ball_action = None;
        return Status::Failure;
    }
    let Some(target) = board.last_kick_target else {
        return Status::Failure;
    };
    if let Some(BallAction::Shoot { opening, .. }) = board.last_ball_action
        && is_allowed_to_switch(board)
    {
        let Some(ball) = execution_ball(board) else {
            return Status::Failure;
        };
        if !reachable_openings(board, ball, opening)
            .any(|(region, _)| region.0.y() < target.y() && target.y() < region.1.y())
        {
            board.ball_action = None;
            return Status::Failure;
        }
    }
    apply_kick_target(board, target)
}

fn kickoff_kick(blackboard: &mut Blackboard) -> Status {
    if kick(blackboard) == Status::Failure {
        return Status::Failure;
    }
    if let Some(ground_to_field) = blackboard.world_state.robot.ground_to_field
        && let Some(BodyMotion::Kick {
            ball_position,
            target_speed,
            soft,
            quick,
            strong,
            ..
        }) = blackboard.body_motion.as_mut()
    {
        let target = ground_to_field * *ball_position + vector![-1.0, 5.0];
        *target_speed = 1.0;
        *soft = false;
        *quick = true;
        *strong = false;
        return apply_kick_target(blackboard, target);
    }
    Status::Failure
}

pub fn apply_kick_target(
    blackboard: &mut Blackboard,
    target_position_in_field: Point2<Field>,
) -> Status {
    if let Some(ground_to_field) = blackboard.world_state.robot.ground_to_field
        && let Some(BodyMotion::Kick {
            ball_position,
            kick_direction,
            ..
        }) = blackboard.body_motion.as_mut()
    {
        let target_position = ground_to_field.inverse() * target_position_in_field;
        *kick_direction = Orientation2::from_vector(target_position - *ball_position);
        blackboard.kick_target = Some(target_position);
        if blackboard.last_motion_type != Some(MotionType::Kick) {
            blackboard.last_kick_target = Some(target_position_in_field);
        }
        return Status::Success;
    }

    Status::Failure
}

pub fn kick_strength_subtree() -> Node<Blackboard> {
    selection!(
        condition!(is_last_motion_type, MotionType::Kick),
        sequence!(
            condition!(is_target_in_strong_kick_range),
            condition!(allow_strong_kicks),
            action!(use_strong_kick)
        ),
        action!(disable_strong_kick)
    )
}

pub fn is_target_in_strong_kick_range(blackboard: &mut Blackboard) -> bool {
    if blackboard.ball_action == Some(BallAction::Intercept) {
        return false;
    }
    let (Some(target), Some(BodyMotion::Kick { ball_position, .. })) =
        (blackboard.kick_target, &blackboard.body_motion)
    else {
        return false;
    };
    let minimum = blackboard
        .parameters
        .kicking
        .strong_kick_min_target_distance;
    if let Some(transform) = blackboard.world_state.robot.ground_to_field {
        let field = &blackboard.field_dimensions;
        let field_target = transform * target;
        let tolerance = 1e-5;
        if field_target.x() >= field.length / 2.0 - tolerance
            && field_target.y().abs() <= field.goal_inner_width / 2.0 + tolerance
        {
            return goal_mouth(field, Half::Opponent).distance_to(transform * *ball_position)
                > minimum;
        }
    }
    (target - *ball_position).norm() >= minimum
}

pub fn allow_strong_kicks(blackboard: &mut Blackboard) -> bool {
    blackboard.parameters.kicking.allow_strong_kicks
}

fn use_last_kick_settings(blackboard: &mut Blackboard) {
    if let Some(MotionCommand::Kick {
        strong: last_strong,
        soft: last_soft,
        quick: last_quick,
        target_speed: last_target_speed,
        kick_direction: last_direction,
        ..
    }) = blackboard.last_motion_command
        && let Some(BodyMotion::Kick {
            strong: motion_strong,
            soft,
            quick,
            target_speed,
            kick_direction,
            ..
        }) = blackboard.body_motion.as_mut()
    {
        *motion_strong = last_strong;
        *soft = last_soft;
        *quick = last_quick;
        *target_speed = last_target_speed;
        *kick_direction = last_direction;
    }
}

pub fn use_kick(blackboard: &mut Blackboard, strong: bool) -> Status {
    if let Some(BodyMotion::Kick {
        strong: motion_strong,
        ..
    }) = blackboard.body_motion.as_mut()
    {
        *motion_strong = strong;

        return Status::Success;
    }
    Status::Failure
}

pub fn use_strong_kick(blackboard: &mut Blackboard) -> Status {
    use_kick(blackboard, true)
}

pub fn disable_strong_kick(blackboard: &mut Blackboard) -> Status {
    use_kick(blackboard, false)
}

pub fn intercept(blackboard: &mut Blackboard) -> Status {
    if let Some(BodyMotion::Kick {
        ball_position,
        ball_velocity,
        kick_direction: motion_kick_direction,
        ..
    }) = blackboard.body_motion.as_mut()
    {
        if ball_velocity.norm() < f32::EPSILON {
            return Status::Failure;
        }
        let time_to_closest_approach =
            -(*ball_position).coords().dot(ball_velocity) / ball_velocity.norm_squared();
        if time_to_closest_approach < 0.0 {
            return Status::Failure;
        }

        let interception_point = *ball_position + *ball_velocity * time_to_closest_approach;
        if interception_point.x()
            < blackboard
                .parameters
                .kicking
                .minimum_interception_forward_distance
        {
            return Status::Failure;
        }

        if interception_point.coords().norm()
            > blackboard
                .parameters
                .ball
                .interception
                .maximum_intercept_distance
        {
            return Status::Failure;
        }

        let kick_direction = Orientation2::from_vector(*ball_position - interception_point);

        // The policy needs the observed position and velocity together.
        // Use the predicted interception point only to choose kick direction.
        blackboard.kick_target = Some(*ball_position);
        *motion_kick_direction = kick_direction;
        return Status::Success;
    }
    Status::Failure
}
pub fn set_kick_target_beyond_ball(blackboard: &mut Blackboard) -> Status {
    if let Some(ground_to_field) = blackboard.world_state.robot.ground_to_field
        && let Some(ball_in_ground) = kick_ball_position_in_ground(blackboard, &ground_to_field)
        && let Some(BodyMotion::Kick {
            kick_direction: motion_kick_direction,
            ..
        }) = blackboard.body_motion.as_mut()
    {
        if blackboard.last_motion_type != Some(MotionType::Kick) {
            let Some(direction) = ball_in_ground.coords().try_normalize(f32::EPSILON) else {
                return Status::Failure;
            };
            let kick_target = ground_to_field * (ball_in_ground + direction * 10.0);
            blackboard.last_kick_target = Some(kick_target);
        }

        if let Some(target_in_field) = blackboard.last_kick_target {
            let field_to_ground = ground_to_field.inverse();
            let target_position = field_to_ground * target_in_field;
            let kick_direction = Orientation2::from_vector(target_position - ball_in_ground);

            blackboard.kick_target = Some(target_position);
            *motion_kick_direction = kick_direction;

            return Status::Success;
        }
    }
    Status::Failure
}

fn kick_ball_position_in_ground(
    blackboard: &Blackboard,
    ground_to_field: &Isometry2<Ground, Field>,
) -> Option<Point2<Ground>> {
    blackboard
        .visual_kick_ball_position
        .as_ref()
        .map(|ball| ball.position)
        .or_else(|| {
            blackboard
                .ball
                .as_ref()
                .map(|ball| ground_to_field.inverse() * ball.position)
        })
}
