use crate::dji::robomas::RobomasCore;

#[test]
fn output_frames_group_and_encode_motor_currents() {
    let mut core = RobomasCore::new();
    core.set_output(1, 0x1234);
    core.set_output(4, -2);
    core.set_output(5, 0x0102);
    core.set_output(8, -256);
    core.set_output(0, 1);
    core.set_output(9, 1);

    let [first, second] = core.output_frame();
    assert_eq!(first.id, 0x200);
    assert_eq!(first.output, [0x12, 0x34, 0, 0, 0, 0, 0xff, 0xfe]);
    assert_eq!(second.id, 0x1ff);
    assert_eq!(second.output, [0x01, 0x02, 0, 0, 0, 0, 0xff, 0x00]);
}

#[test]
fn output_current_is_clamped_to_c620_limits() {
    let mut core = RobomasCore::new();
    core.set_output(1, i16::MAX);
    core.set_output(2, i16::MIN);

    let [first, second] = core.output_frame();
    assert_eq!(first.output, [0x40, 0x00, 0xc0, 0x00, 0, 0, 0, 0]);
    assert_eq!(second.output, [0; 8]);
}

#[test]
fn output_percent_scales_and_clamps_current() {
    let mut core = RobomasCore::new();
    core.set_output_percent(1, 0.5);
    core.set_output_percent(2, -0.5);
    core.set_output_percent(3, 2.0);
    core.set_output_percent(4, -2.0);

    let [first, _] = core.output_frame();
    assert_eq!(
        first.output,
        [0x20, 0x00, 0xe0, 0x00, 0x40, 0x00, 0xc0, 0x00]
    );
}

#[test]
fn parse_returns_zero_based_index_and_updates_the_matching_motor() {
    let mut core = RobomasCore::new();

    assert_eq!(
        core.parse(0x201, [0x01, 0x23, 0xff, 0xfe, 0x00, 0x56, 42, 0]),
        Some(0)
    );
    assert_eq!(
        core.parse(0x208, [0x04, 0x56, 0x00, 0x78, 0xff, 0x00, 63, 0]),
        Some(7)
    );

    assert_eq!(core.angle(1), Some(0x0123));
    assert_eq!(core.rpm(1), Some(-2));
    assert_eq!(core.current(1), Some(0x0056));
    assert_eq!(core.temperature(1), Some(42));

    let last = core.motor_data(8).unwrap();
    assert_eq!(last.angle, 0x0456);
    assert_eq!(last.rpm, 0x0078);
    assert_eq!(last.current, -256);
    assert_eq!(last.temperature, 63);
}

#[test]
fn invalid_receive_and_motor_ids_return_none() {
    let mut core = RobomasCore::new();

    assert_eq!(core.parse(0x200, [0xff; 8]), None);
    assert_eq!(core.parse(0x209, [0xff; 8]), None);
    assert_eq!(core.angle(1), Some(0));
    assert_eq!(core.angle(8), Some(0));

    for motor_id in [0, 9] {
        assert!(core.motor_data(motor_id).is_none());
        assert_eq!(core.angle(motor_id), None);
        assert_eq!(core.rpm(motor_id), None);
        assert_eq!(core.current(motor_id), None);
        assert_eq!(core.temperature(motor_id), None);
    }
}
