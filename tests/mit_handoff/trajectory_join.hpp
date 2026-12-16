// Test-only adapter for test.cpp. Feed J3 reference samples into the real
// subscription in process. No ROS command publisher or serial transport.
void trajectory_join(const std::string &yaml)
{
  Driver driver;
  auto info = fixture(1, false);
  bus.motors[1].pos = -0.2f;
  bus.motors[2].pos = -0.5f;
  CHECK(driver.on_init(info) == Result::SUCCESS);
  CHECK(driver.on_configure(State{}) == Result::SUCCESS);
  CHECK(driver.on_activate(State{}) == Result::SUCCESS);
  auto commands = driver.export_command_interfaces();
  auto states = driver.export_state_interfaces();
  Controller arm, grip;
  activate(arm, "b601_mit_arm", yaml, commands, states);
  activate(grip, "b601_mit_gripper", yaml, commands, states);
  auto node = arm.get_node();
  auto group = node->get_node_base_interface()->get_default_callback_group();
  auto input = group->find_subscription_ptrs_if([](const auto &sub) {
    return std::string(sub->get_topic_name()) == "/b601_mit_arm/joint_target";
  });
  CHECK(input);
  auto send = [&](double q, double velocity) {
    auto msg = std::make_shared<b601_target_interfaces::msg::MitTarget>();
    for (int i = 0; i < 6; ++i)
    {
      msg->target.name.push_back("joint" + std::to_string(i + 1));
      msg->target.position.push_back(i == 2 ? q : bus.motors[i].pos);
      msg->target.velocity.push_back(i == 2 ? velocity : 0.0);
    }
    std::shared_ptr<void> payload = msg;
    input->handle_message(payload, rclcpp::MessageInfo{});
  };
  auto stamp = node->now();
  // The controller stamps input in its ROS clock, so advance that clock too.
  auto *clock = node->get_clock()->get_clock_handle();
  CHECK(rcl_enable_ros_time_override(clock) == RCL_RET_OK);
  CHECK(rcl_set_ros_time_override(clock, stamp.nanoseconds()) == RCL_RET_OK);
  auto tick = [&]() {
    stamp = stamp + dt;
    CHECK(rcl_set_ros_time_override(clock, stamp.nanoseconds()) == RCL_RET_OK);
    CHECK(driver.read(stamp, dt) == hw::return_type::OK);
    CHECK(arm.update(stamp, dt) == controller_interface::return_type::OK);
    CHECK(grip.update(stamp, dt) == controller_interface::return_type::OK);
    CHECK(driver.write(stamp, dt) == hw::return_type::OK);
    CHECK(bus.frames.size() >= 7);
    auto frame = bus.frames[bus.frames.size() - 5];
    CHECK(frame.id == 3 && std::abs(frame.kp - 120.025) < 1e-4);
    return frame;
  };
  const auto initial = tick();
  const double actual = bus.motors[2].pos;
  std::string name;
  double previous;
  int count;
  while (std::cin >> name >> previous >> count)
  {
    send(previous, 0.0);
    for (int i = 0; i < 20; ++i) tick();
    // No new message for a second, longer than the velocity timeout.
    for (int i = 0; i < 200; ++i)
    {
      auto held = tick();
      CHECK(std::abs(held.pos - previous) < 1e-6 && held.ff == initial.ff);
    }
    for (int i = 0; i < count; ++i)
    {
      double q, velocity;
      CHECK(std::cin >> q >> velocity);
      send(q, velocity);
      // Continue ticking after the last sample with no new command.
      const int cycles = i + 1 == count ? 20 : 4;
      for (int j = 0; j < cycles; ++j)
      {
        auto frame = tick();
        CHECK(frame.ff == initial.ff);
        CHECK(std::abs(frame.vel - velocity) < 1e-6);
        std::cout << "TRACE " << name << " " << (4 * i + j + 1) * 5 << " "
                  << frame.pos << " " << frame.kp * (frame.pos - actual) << " "
                  << frame.kd * frame.vel << std::endl;
      }
    }
  }
  CHECK(driver.on_deactivate(State{}) == Result::SUCCESS);
}
