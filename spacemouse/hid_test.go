package spacemouse

import (
	"context"
	"encoding/binary"
	"errors"
	"sync"
	"testing"
	"time"

	"github.com/sstallion/go-hid"

	"go.viam.com/rdk/components/input"
	"go.viam.com/rdk/logging"
	"go.viam.com/test"
)

type eventCollector struct {
	mu     sync.Mutex
	events []input.Event
}

func (ec *eventCollector) record(e input.Event) {
	ec.mu.Lock()
	defer ec.mu.Unlock()
	ec.events = append(ec.events, e)
}

func (ec *eventCollector) snapshot() []input.Event {
	ec.mu.Lock()
	defer ec.mu.Unlock()
	out := make([]input.Event, len(ec.events))
	copy(out, ec.events)
	return out
}

func TestHandleReport_AxisChangeEmitsEvent(t *testing.T) {
	d := *LookupDevice(0x256f, 0xc63a)
	ec := &eventCollector{}
	r := NewReader(d, "", "", logging.NewTestLogger(t), ec.record)

	report := make([]byte, 13)
	report[0] = 1
	binary.LittleEndian.PutUint16(report[1:], uint16(175)) // X at ~0.5

	r.handleReport(report)

	events := ec.snapshot()
	test.That(t, len(events), test.ShouldEqual, 1)
	test.That(t, events[0].Control, test.ShouldEqual, input.AbsoluteX)
	test.That(t, events[0].Event, test.ShouldEqual, input.PositionChangeAbs)
	test.That(t, events[0].Value, test.ShouldAlmostEqual, 0.5, 0.01)
}

func TestHandleReport_SameValueDoesNotRepeat(t *testing.T) {
	d := *LookupDevice(0x256f, 0xc63a)
	ec := &eventCollector{}
	r := NewReader(d, "", "", logging.NewTestLogger(t), ec.record)

	report := make([]byte, 13)
	report[0] = 1
	binary.LittleEndian.PutUint16(report[1:], uint16(175))

	r.handleReport(report)
	r.handleReport(report)
	r.handleReport(report)

	events := ec.snapshot()
	test.That(t, len(events), test.ShouldEqual, 1)
}

func deflectedReport() []byte {
	report := make([]byte, 13)
	report[0] = 1
	binary.LittleEndian.PutUint16(report[1:], uint16(175))
	return report
}

func TestRepeatHeldAxes_RepeatsADeflectedAxisAfterTheInterval(t *testing.T) {
	d := *LookupDevice(0x256f, 0xc63a)
	ec := &eventCollector{}
	r := NewReader(d, "", "", logging.NewTestLogger(t), ec.record)

	r.handleReport(deflectedReport())
	now := time.Now()
	r.repeatHeldAxes(now.Add(axisRepeatInterval / 2))
	test.That(t, len(ec.snapshot()), test.ShouldEqual, 1)

	// No report has arrived since: the repeat does not depend on one.
	r.repeatHeldAxes(now.Add(axisRepeatInterval + time.Millisecond))
	r.repeatHeldAxes(now.Add(axisRepeatInterval + 2*time.Millisecond))
	events := ec.snapshot()
	test.That(t, len(events), test.ShouldEqual, 2)
	test.That(t, events[1].Control, test.ShouldEqual, input.AbsoluteX)
	test.That(t, events[1].Event, test.ShouldEqual, input.PositionChangeAbs)
	test.That(t, events[1].Value, test.ShouldEqual, events[0].Value)
}

func TestRepeatHeldAxes_CenteredAxisDoesNotRepeat(t *testing.T) {
	d := *LookupDevice(0x256f, 0xc63a)
	ec := &eventCollector{}
	r := NewReader(d, "", "", logging.NewTestLogger(t), ec.record)
	r.repeatHeldAxes(time.Now().Add(time.Hour))
	test.That(t, ec.snapshot(), test.ShouldBeEmpty)
}

// quietHandle delivers its reports and then times out on every read, as a
// device does that has nothing to report.
type quietHandle struct {
	reports [][]byte
	reads   int
}

func (h *quietHandle) ReadWithTimeout(buf []byte, timeout time.Duration) (int, error) {
	h.reads++
	if len(h.reports) > 0 {
		n := copy(buf, h.reports[0])
		h.reports = h.reports[1:]
		return n, nil
	}
	time.Sleep(timeout)
	return 0, hid.ErrTimeout
}

func (h *quietHandle) Close() error { return nil }

func TestReadLoop_RepeatsAHeldAxisThenZeroesItAfterSilenceWithoutDisconnecting(t *testing.T) {
	d := *LookupDevice(0x256f, 0xc63a)
	ec := &eventCollector{}
	r := NewReader(d, "", "", logging.NewTestLogger(t), ec.record)
	h := &quietHandle{reports: [][]byte{deflectedReport()}}

	ctx, cancel := context.WithTimeout(context.Background(), 2*readSilenceLimit)
	defer cancel()
	r.readLoop(ctx, h)

	events := ec.snapshot()
	test.That(t, len(events), test.ShouldBeGreaterThan, 0)
	held := events[0].Value
	test.That(t, held, test.ShouldNotEqual, 0)
	var repeats, zeros int
	for _, e := range events {
		test.That(t, e.Event, test.ShouldEqual, input.PositionChangeAbs)
		test.That(t, e.Control, test.ShouldEqual, input.AbsoluteX)
		switch e.Value {
		case held:
			test.That(t, zeros, test.ShouldEqual, 0)
			repeats++
		case 0:
			zeros++
		default:
			t.Fatalf("unexpected axis value %v", e.Value)
		}
	}
	// The first event and a repeat about every axisRepeatInterval until the
	// silence limit, then one zero and nothing after it.
	test.That(t, repeats, test.ShouldBeBetweenOrEqual, 4, 6)
	test.That(t, zeros, test.ShouldEqual, 1)
	axes, _ := r.Snapshot()
	test.That(t, axes, test.ShouldResemble, [6]float64{})
}

func TestHandleReport_ButtonPressReleaseTransitions(t *testing.T) {
	d := *LookupDevice(0x256f, 0xc63a)
	ec := &eventCollector{}
	r := NewReader(d, "", "", logging.NewTestLogger(t), ec.record)

	// Press left.
	r.handleReport([]byte{3, 0b01, 0, 0})
	// Keep pressed — no new event.
	r.handleReport([]byte{3, 0b01, 0, 0})
	// Also press right — one new event.
	r.handleReport([]byte{3, 0b11, 0, 0})
	// Release left — one new event (left released).
	r.handleReport([]byte{3, 0b10, 0, 0})

	events := ec.snapshot()
	test.That(t, len(events), test.ShouldEqual, 3)
	test.That(t, events[0].Event, test.ShouldEqual, input.ButtonPress)
	test.That(t, events[1].Event, test.ShouldEqual, input.ButtonPress)
	test.That(t, events[2].Event, test.ShouldEqual, input.ButtonRelease)
}

func TestSnapshot_TracksLatest(t *testing.T) {
	d := *LookupDevice(0x256f, 0xc63a)
	r := NewReader(d, "", "", logging.NewTestLogger(t), func(input.Event) {})

	report := make([]byte, 13)
	report[0] = 1
	var xRaw int16 = 350
	var yRaw int16 = -350
	binary.LittleEndian.PutUint16(report[1:], uint16(xRaw))
	binary.LittleEndian.PutUint16(report[3:], uint16(yRaw)) // Y Viam value = -(-350)/350 = +1
	r.handleReport(report)

	axes, _ := r.Snapshot()
	test.That(t, axes[AxisX], test.ShouldAlmostEqual, 1.0)
	test.That(t, axes[AxisY], test.ShouldAlmostEqual, 1.0)
}

func TestParseHex16(t *testing.T) {
	v, err := parseHex16("")
	test.That(t, err, test.ShouldBeNil)
	test.That(t, v, test.ShouldEqual, uint16(0))

	v, err = parseHex16("256f")
	test.That(t, err, test.ShouldBeNil)
	test.That(t, v, test.ShouldEqual, uint16(0x256f))

	v, err = parseHex16("0x256F")
	test.That(t, err, test.ShouldBeNil)
	test.That(t, v, test.ShouldEqual, uint16(0x256f))

	_, err = parseHex16("notahex")
	test.That(t, err, test.ShouldNotBeNil)

	_, err = parseHex16("1ffff")
	test.That(t, err, test.ShouldNotBeNil)
}

func TestMultiAxisPath_PicksTheMultiAxisInterface(t *testing.T) {
	infos := []hid.DeviceInfo{
		{Path: "/dev/hidraw3", UsagePage: 0x01, Usage: 0x06},
		{Path: "/dev/hidraw4", UsagePage: 0x01, Usage: 0x02},
		{Path: "/dev/hidraw5", UsagePage: 0x01, Usage: 0x08},
	}
	path, err := multiAxisPath(infos, 0x256f, 0xc652, "")
	test.That(t, err, test.ShouldBeNil)
	test.That(t, path, test.ShouldEqual, "/dev/hidraw5")
}

func TestMultiAxisPath_MatchesTheSerial(t *testing.T) {
	infos := []hid.DeviceInfo{
		{Path: "/dev/hidraw0", SerialNbr: "A", UsagePage: 0x01, Usage: 0x08},
		{Path: "/dev/hidraw1", SerialNbr: "B", UsagePage: 0x01, Usage: 0x08},
	}
	path, err := multiAxisPath(infos, 0x256f, 0xc63a, "B")
	test.That(t, err, test.ShouldBeNil)
	test.That(t, path, test.ShouldEqual, "/dev/hidraw1")
}

func TestMultiAxisPath_FailsWhenNoMultiAxisInterfaceIsConnected(t *testing.T) {
	infos := []hid.DeviceInfo{{Path: "/dev/hidraw0", SerialNbr: "A", UsagePage: 0x01, Usage: 0x08}}
	_, err := multiAxisPath(nil, 0x256f, 0xc63a, "")
	test.That(t, err, test.ShouldNotBeNil)
	_, err = multiAxisPath(infos, 0x256f, 0xc63a, "B")
	test.That(t, err, test.ShouldNotBeNil)
}

func TestRun_LogsEachDistinctOpenFailureOnceAndTheOpenThatFollows(t *testing.T) {
	ctx, cancel := context.WithCancel(context.Background())
	defer cancel()
	results := []error{
		errors.New("permission denied"),
		errors.New("permission denied"),
		errors.New("no multi-axis controller is connected"),
		nil,
	}
	calls := 0
	defer func(orig func(uint16, uint16, string, string) (hidHandle, error)) { hidOpen = orig }(hidOpen)
	hidOpen = func(uint16, uint16, string, string) (hidHandle, error) {
		err := results[calls]
		calls++
		if err != nil {
			return nil, err
		}
		cancel()
		return &quietHandle{}, nil
	}

	logger, logs := logging.NewObservedTestLogger(t)
	r := NewReader(*LookupDevice(0x256f, 0xc63a), "", "", logger, func(input.Event) {})
	r.Run(ctx)

	test.That(t, calls, test.ShouldEqual, 4)
	warnings := logs.FilterMessage("cannot open the SpaceMouse; retrying until it opens").All()
	test.That(t, len(warnings), test.ShouldEqual, 2)
	test.That(t, warnings[0].Level.String(), test.ShouldEqual, "warn")
	test.That(t, warnings[0].ContextMap()["err"], test.ShouldEqual, "permission denied")
	test.That(t, warnings[1].ContextMap()["err"], test.ShouldEqual, "no multi-axis controller is connected")
	opened := logs.FilterMessage("opened the SpaceMouse").All()
	test.That(t, len(opened), test.ShouldEqual, 1)
	test.That(t, opened[0].Level.String(), test.ShouldEqual, "info")
}
