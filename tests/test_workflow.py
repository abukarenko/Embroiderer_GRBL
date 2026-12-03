"""Workflow tests on the actual ARM ELF, including the realtime HOLD state machine.
Run: python tests/test_workflow.py build/manual/Vyshivatel.elf
"""
import struct
import unittest
from test_firmware import Board, level


def fbits(value):
    return struct.unpack('<I', struct.pack('<f', value))[0]


def resume(b):
    b.write('sys_rt_exec_state', b.read('sys_rt_exec_state')[0] | 2)


def hold(b):
    b.write('sys_rt_exec_state', b.read('sys_rt_exec_state')[0] | 8)


class WorkflowTests(unittest.TestCase):
    def setUp(self):
        self.b = Board()
        b = self.b
        b.uc.mem_write(b.symbols['sys'] + 7, bytes([100, 100, 100]))
        b.call('grbl_platform_spindle_init')
        b.call('plan_reset')

    def config(self, text):
        self.assertEqual(self.b.command(text), 0, text)

    def motor(self, speed=740):
        self.b.call('spindle_set_state', 16, fbits(speed))

    def real(self):
        self.b.real_realtime = True

    def motion(self, condition=0, x=1, y=0, speed=0):
        b = self.b
        b.mock_planner = True
        b.uc.mem_write(b.symbols['settings'], struct.pack('<4f', 100, 100, 100, 100))
        b.uc.mem_write(0x2000D000, struct.pack('<4f', x, y, 0, 0))
        b.uc.mem_write(0x2000D100, struct.pack('<ffB3x', 1000, speed, condition))
        b.call('mc_line', 0x2000D000, 0x2000D100)

    def test_settings_defaults_validation_and_persistence(self):
        b = self.b
        self.config('$$')
        for line in [b'$37=0.0', b'$38=1', b'$39=0.000', b'$40=4', b'$41=0']:
            self.assertIn(line, b.serial)
        for text in ['$37=65', '$38=0', '$39=12.5', '$40=7', '$41=1']:
            self.config(text)
        b.reload_settings()
        b.serial.clear()
        self.config('$$')
        for line in [b'$37=65.0', b'$38=0', b'$39=12.500', b'$40=7', b'$41=1']:
            self.assertIn(line, b.serial)
        for text in ['$37=49', '$37=101', '$38=2', '$38=0.5', '$39=100001', '$40=11', '$40=2.5', '$41=2']:
            self.assertNotEqual(b.command(text), 0, text)

    def test_v14_migration_preserves_profile_motion_and_coordinates(self):
        b = self.b
        for text in ['$33=6', '$34=34', '$35=54', '$36=88']:
            self.config(text)
        old = bytearray(b.read('settings')[:120])
        checksum = 0
        for value in old:
            checksum = (((checksum << 1) & 255) | (checksum >> 7))
            checksum = (checksum + value) & 255
        image = bytearray(2048)
        image[0] = 14
        image[1:121] = old
        image[121] = checksum
        image[512:768] = bytes(range(256))
        b.uc.mem_write(0x0803F800, bytes(image))
        b.call('eeprom_init')
        self.assertEqual(b.call('settings_read_boot_neutral_pwm'), 340)
        b.reload_settings()
        self.assertEqual(bytes(b.read('settings')[:118]), bytes(old[:118]))
        self.assertEqual(b.read('EE_Buffer')[0], 15)
        self.assertEqual(bytes(b.read('EE_Buffer')[512:768]), bytes(range(256)))
        self.assertEqual(b.call('embroidery_can_auto_start'), 1)

    def test_auto_start_waits_for_fresh_cycle(self):
        b = self.b
        self.config('$37=65')
        b.events = [level(0), level(1), level(0)]
        self.motion()
        self.assertEqual(len(b.planned), 1)
        self.assertGreaterEqual(b.planned[0][0], 3)
        self.assertEqual(b.planned[0][1][8] & 16, 16)
        expected = 860 if 'embroidery_speed_for_distance_squared' in b.symbols else 650
        self.assertEqual(b.get32(0x40012C34), expected)

    def test_auto_start_disabled_and_explicit_m5_allow_positioning(self):
        b = self.b
        self.config('$38=0')
        self.motion()
        self.assertEqual(b.polls, 1)
        self.assertEqual(b.get32(0x40012C34), 500)
        self.config('$38=1')
        self.assertEqual(b.gc('M5'), 0)
        self.motion()
        self.assertEqual(b.polls, 2)
        self.assertEqual(b.get32(0x40012C34), 500)
        self.assertEqual(b.gc('M100'), 0)
        self.assertEqual(b.call('embroidery_can_auto_start'), 1)

    def test_zero_move_and_rapid_never_auto_start(self):
        b = self.b
        self.motion(x=0)
        self.motion(condition=1)
        self.assertEqual(b.polls, 2)
        self.assertEqual(b.get32(0x40012C34), 500)

    def test_m8_is_nonmodal_trim_and_does_not_switch_flood(self):
        b = self.b
        self.assertEqual(b.gc('M8'), 0)
        self.assertIn(200, b.pwm_history)
        self.assertEqual(b.get32(0x40012C34), 500)
        self.assertEqual(b.call('grbl_platform_coolant_get_flood'), 0)
        before = b.polls
        self.assertEqual(b.gc('G90'), 0)
        self.assertEqual(b.polls, before)

    def mark_stitch(self):
        b = self.b
        self.motor()
        b.call('embroidery_stitch_complete')
        b.events = [level(1), level(0)]
        self.assertEqual(b.call('embroidery_finish_stitch'), 1)

    def test_jump_threshold_and_no_duplicate_trim(self):
        b = self.b
        self.config('$39=10')
        self.mark_stitch()
        b.call('spindle_stop')
        b.pwm_history.clear()
        b.call('embroidery_before_jump', fbits(10))
        self.assertNotIn(200, b.pwm_history)
        b.call('embroidery_before_jump', fbits(0.1))
        self.assertIn(200, b.pwm_history)
        before = b.polls
        b.call('embroidery_before_jump', fbits(100))
        self.assertEqual(b.polls, before)

    def test_m8_suppresses_automatic_trim_until_next_stitch(self):
        b = self.b
        self.config('$39=1')
        self.mark_stitch()
        self.assertEqual(b.gc('M8'), 0)
        before = b.polls
        b.call('embroidery_before_jump', fbits(20))
        self.assertEqual(b.polls, before)

    def test_monochrome_m6_does_not_pause_or_trim_but_m8_does(self):
        b = self.b
        self.config('$41=1')
        self.motor()
        self.assertEqual(b.gc('M6'), 0)
        self.assertEqual(b.polls, 0)
        self.assertEqual(b.get32(0x40012C34), 740)
        self.assertEqual(b.gc('M8'), 0)
        self.assertIn(200, b.pwm_history)

    def test_check_mode_has_no_workflow_side_effects(self):
        b = self.b
        self.config('$41=0')
        b.write('sys', 2)
        before = b.read('settings')
        for line in ['M8', 'M100', 'M6', 'M30', 'G1X1F100']:
            self.assertEqual(b.gc(line), 0, line)
        self.assertEqual(b.polls, 0)
        self.assertEqual(b.read('settings'), before)
        self.assertEqual(b.get32(0x40012C34), 500)

    def test_hold_waits_for_last_penetration_then_stops_and_resumes(self):
        b = self.b
        self.real()
        self.motor()
        b.call('embroidery_stitch_complete')
        b.write('sys_rt_exec_state', 8)
        seen = []
        def inspect(board):
            seen.append((board.read('sys')[0], board.get32(0x40012C34), board.get32(0x4001100c) & 64))
        b.events = [lambda b: None, level(1), level(0), inspect, inspect, resume]
        b.call('protocol_execute_realtime')
        self.assertTrue(any(state == 16 and pwm == 500 for state, pwm, lamp in seen), seen)
        self.assertTrue(any(lamp for state, pwm, lamp in seen), seen)
        self.assertEqual(b.read('sys')[0], 0)
        self.assertEqual(b.get32(0x40012C34), 740)

    def test_hold_during_sensor_wait_requires_new_cycle_after_resume(self):
        b = self.b
        self.real()
        self.motor()
        b.events = [hold, level(1), level(0), level(1), level(0), resume,
                    level(0), level(1), level(0)]
        self.assertEqual(b.call('embroidery_wait_stitch'), 1)
        self.assertGreaterEqual(b.polls, 9)
        self.assertEqual(b.read('sys')[0], 0)
        self.assertEqual(b.get32(0x40012C34), 740)

    def test_tail_pause_after_actual_stitch_and_rearm_after_trim(self):
        b = self.b
        self.config('$40=1')
        self.real()
        self.motor()
        seen = []
        def inspect(board):
            seen.append((board.tick, board.get32(0x4001100c) & 64, board.get32(0x40012C34)))
        b.events = [level(1), level(0)] + [inspect] * 60 + [resume]
        b.call('embroidery_stitch_complete')
        self.assertIn(b'Cut thread tail', b.serial)
        self.assertTrue(any(lamp == 0 and pwm == 500 for tick, lamp, pwm in seen))
        self.assertTrue(any(lamp == 64 and pwm == 500 for tick, lamp, pwm in seen))
        before = bytes(b.serial)
        b.call('embroidery_stitch_complete')
        b.events = [level(1), level(0)]
        b.call('embroidery_finish_stitch')
        self.assertEqual(bytes(b.serial), before)
        self.assertEqual(b.gc('M8'), 0)
        self.motor()
        b.events = [level(1), level(0), lambda b: None, resume]
        b.call('embroidery_stitch_complete')
        self.assertEqual(b.serial.count(b'Cut thread tail'), 2)

    def test_button_debounce_release_and_toggle(self):
        b = self.b
        self.real()
        # Release at boot and allow stable input.
        for _ in range(5):
            b.call('protocol_execute_realtime')
        def press(board):
            board.put32(0x40010C08, board.get32(0x40010C08) & ~(1 << 14))
        def release(board):
            board.put32(0x40010C08, board.get32(0x40010C08) | (1 << 14))
        b.events = [press, release, press, release]
        for _ in range(4):
            b.call('protocol_execute_realtime')
        self.assertEqual(b.read('sys')[0], 0)
        b.events = [press] + [lambda b: None] * 8 + [release] + [lambda b: None] * 5 + [press] + [lambda b: None] * 6
        b.call('protocol_execute_realtime')
        for _ in range(3):
            b.call('protocol_execute_realtime')
        self.assertEqual(b.read('sys')[0], 0)
        self.assertEqual(b.read('sys')[2], 0)

    def test_in3_excluded_from_limit_mask_with_both_polarities(self):
        b = self.b
        for value in [0, 1 << 14]:
            b.put32(0x40010C08, value)
            self.assertEqual(b.call('limits_get_state') & 4, 0)
        self.config('$5=1')
        self.assertEqual(b.call('limits_get_state') & 4, 0)

    def test_hold_during_xy_defers_until_block_and_needle_complete(self):
        b = self.b
        self.real()
        self.motor()
        b.call('embroidery_motion_set_active', 1)
        b.write('sys', 8)
        hold(b)
        b.call('protocol_exec_rt_system')
        self.assertEqual(b.read('sys')[0], 8)
        self.assertEqual(b.get32(0x40012C34), 740)
        self.assertEqual(b.read('sys_rt_exec_state')[0] & 8, 0)
        b.call('embroidery_motion_set_active', 0)
        b.write('sys', 0)
        b.call('embroidery_stitch_complete')
        seen = []
        b.events = [lambda b: None, level(1), level(0),
                    lambda b: seen.append(b.get32(0x40012C34)), resume]
        b.call('protocol_execute_realtime')
        self.assertIn(500, seen)
        self.assertEqual(b.read('sys')[0], 0)

    def test_manual_speed_recalled_after_program_end(self):
        b = self.b
        self.config('$37=65')
        b.call('embroidery_remember_speed', fbits(680))
        self.assertEqual(b.gc('M30'), 0)
        b.events = [level(1), level(0)]
        self.motion()
        expected = 860 if 'embroidery_speed_for_distance_squared' in b.symbols else 680
        self.assertEqual(b.get32(0x40012C34), expected)

    def test_explicit_s0_does_not_auto_restart(self):
        b = self.b
        self.assertEqual(b.gc('M3S0'), 0)
        self.motion(condition=16, speed=0)
        self.assertEqual(b.get32(0x40012C34), 500)
        self.assertEqual(b.planned[0][0], 1)

    def test_tail_counter_counts_stitches_not_rapids_and_can_be_disabled(self):
        b = self.b
        self.config('$40=2')
        self.real()
        self.mark_stitch()
        self.assertNotIn(b'Cut thread tail', b.serial)
        b.call('spindle_stop')
        self.motion(condition=1, x=5)
        self.assertNotIn(b'Cut thread tail', b.serial)
        self.motor()
        b.events = [level(1), level(0), lambda b: None, resume]
        b.call('embroidery_stitch_complete')
        self.assertEqual(b.serial.count(b'Cut thread tail'), 1)
        b.call('spindle_stop')
        self.config('$40=0')
        self.assertEqual(b.gc('M100'), 0)
        self.mark_stitch()
        self.assertEqual(b.serial.count(b'Cut thread tail'), 1)

    def test_reset_during_deferred_hold_aborts_without_motion(self):
        b = self.b
        self.real()
        self.motor()
        b.events = [hold, level(1), lambda b: b.write('sys_rt_exec_state', 16)]
        self.assertEqual(b.call('embroidery_wait_stitch'), 0)
        self.assertEqual(b.read('sys')[1], 1)
        self.assertEqual(b.planned, [])
        self.assertEqual(b.get32(0x40012C34), 500)

    def test_auto_trim_interrupted_by_hold_retries_before_jump(self):
        b = self.b
        self.config('$39=1')
        self.mark_stitch()
        b.call('spindle_stop')
        self.real()
        b.events = [hold, lambda b: None, resume]
        b.output_history.clear()
        b.call('embroidery_before_jump', fbits(20))
        # A cancelled pulse, neutral during hold, then a complete trim pulse.
        history = b.output_history
        groups = [v for i, v in enumerate(history) if i == 0 or v != history[i-1]]
        self.assertEqual(groups[-4:], [200, 500, 200, 500])
        self.assertGreaterEqual(b.tick, 1000)

    def test_auto_variant_explicit_m3_without_s_with_autostart_disabled(self):
        b = self.b
        if 'embroidery_speed_for_distance_squared' not in b.symbols:
            self.skipTest('Automatic speed only')
        self.config('$38=0')
        self.assertEqual(b.gc('M3'), 0)
        b.events = [level(1), level(0)]
        self.motion(condition=16)
        self.assertEqual(b.get32(0x40012C34), 860)
        self.assertGreaterEqual(b.planned[0][0], 2)

    def test_resume_uses_command_speed_not_speed_with_override_applied_twice(self):
        b = self.b
        self.real()
        b.uc.mem_write(b.symbols['sys'] + 9, bytes([150]))
        self.motor(600)
        self.assertEqual(b.get32(0x40012C34), 860)
        b.call('embroidery_stitch_complete')
        hold(b)
        def change_override(board):
            board.uc.mem_write(board.symbols['sys'] + 9, bytes([100]))
        b.events = [lambda b: None, level(1), level(0), change_override, resume]
        b.call('protocol_execute_realtime')
        self.assertEqual(b.get32(0x40012C34), 600)

    def test_m2_finishes_last_stitch_without_trimming_and_allows_restart(self):
        b = self.b
        self.motor()
        b.call('embroidery_stitch_complete')
        b.events = [level(1), level(0)]
        self.assertEqual(b.gc('M2'), 0)
        self.assertEqual(b.polls, 2)
        self.assertNotIn(200, b.pwm_history)
        self.assertEqual(b.get32(0x40012C34), 500)
        self.assertEqual(b.call('embroidery_can_auto_start'), 1)


if __name__ == '__main__':
    unittest.main()
