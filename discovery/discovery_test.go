package discovery

import (
	"testing"

	"go.viam.com/rdk/utils"
	"go.viam.com/test"

	"github.com/viam-labs/spacemouse/spacemouse"
)

func TestSuggestedConfig_IdentifiesTheDeviceWithoutItsPath(t *testing.T) {
	inst := spacemouse.DeviceInstance{
		Device:       *spacemouse.LookupDevice(0x256f, 0xc63a),
		SerialNumber: "ABC123",
		Path:         "/dev/hidraw0",
	}
	conf := suggestedConfig(inst)
	test.That(t, conf.Name, test.ShouldEqual, "spacemouse-ABC123")
	test.That(t, conf.Attributes, test.ShouldResemble, utils.AttributeMap{
		"vendor_id":  "256f",
		"product_id": "c63a",
		"serial":     "ABC123",
	})
}

func TestSuggestedConfig_LeavesOutAnEmptySerial(t *testing.T) {
	inst := spacemouse.DeviceInstance{
		Device: *spacemouse.LookupDevice(0x256f, 0xc63a),
		Path:   "/dev/hidraw0",
	}
	conf := suggestedConfig(inst)
	test.That(t, conf.Name, test.ShouldEqual, "spacemouse")
	test.That(t, conf.Attributes, test.ShouldResemble, utils.AttributeMap{
		"vendor_id":  "256f",
		"product_id": "c63a",
	})
}
