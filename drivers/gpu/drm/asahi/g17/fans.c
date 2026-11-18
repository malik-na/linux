// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * The M5 thermal governor's sensor and fan calls (thermal.rs). The thermal
 * core and the SMC hwmon cell have stubs where they are not built; Rust
 * reaches them through these.
 */
#include <linux/device.h>
#include <linux/err.h>
#include <linux/mfd/macsmc.h>
#include <linux/of.h>
#include <linux/thermal.h>
#include "fans.h"

int asahi_zone_temp(const char *name, int *temp)
{
	struct thermal_zone_device *zone = thermal_zone_get_zone_by_name(name);

	if (IS_ERR_OR_NULL(zone))
		return zone ? PTR_ERR(zone) : -ENODEV;
	return thermal_zone_get_temp(zone, temp);
}

int asahi_fans_request(struct device *dev, unsigned int permille, unsigned int min_step_rpm)
{
	return macsmc_hwmon_fans_request(dev, permille, min_step_rpm);
}

/*
 * Whether a fan node names the keys a kernel fan request needs to set it: its
 * mode, target, minimum and maximum.
 */
static bool asahi_fan_settable(const struct device_node *fan)
{
	return of_property_present(fan, "apple,fan-mode") &&
	       of_property_present(fan, "apple,fan-target") &&
	       of_property_present(fan, "apple,fan-minimum") &&
	       of_property_present(fan, "apple,fan-maximum");
}

/*
 * Whether an SMC hwmon node describes what the hotspot fan assistance needs:
 * the SoC hotspot, the SMC's TCMb key, as the only key of the SoC die
 * temperature zone (apple,soc-die-keys), which is the input the assistance
 * reads, and at least one settable fan a policy may set
 * (apple,fan-manual-control). A kernel fan request writes every fan that
 * names its mode key, so every such fan must have apple,fan-manual-control:
 * one fan opened to a policy does not open its siblings.
 */
static bool asahi_hotspot_node_described(const struct device_node *np)
{
	bool manual_fan = false;

	if (!np || of_property_count_strings(np, "apple,soc-die-keys") != 1 ||
	    of_property_match_string(np, "apple,soc-die-keys", "TCMb") != 0)
		return false;
	for_each_child_of_node_with_prefix(np, child, "fan-") {
		bool manual = of_property_read_bool(child, "apple,fan-manual-control");

		if (!manual && of_property_present(child, "apple,fan-mode"))
			return false;
		manual_fan |= manual && asahi_fan_settable(child);
	}
	return manual_fan;
}

/* Whether a node and every node above it are available. */
static bool asahi_node_path_available(const struct device_node *np)
{
	struct device_node *node = of_node_get((struct device_node *)np);

	while (node) {
		struct device_node *parent;

		if (!of_device_is_available(node)) {
			of_node_put(node);
			return false;
		}
		parent = of_get_parent(node);
		of_node_put(node);
		node = parent;
	}
	return true;
}

/*
 * Whether some available SMC hwmon node in the device tree describes the
 * hotspot fan assistance: whether the governor runs for it at all. Without
 * one (absent or disabled) it never does, whether or not a hwmon driver binds.
 * The fans are only ever set through asahi_fans_request_described(), which
 * checks the node of the provider it writes to.
 */
bool asahi_fans_hotspot_described(void)
{
	struct device_node *np;

	for_each_compatible_node(np, NULL, "apple,smc-hwmon") {
		if (asahi_node_path_available(np) && asahi_hotspot_node_described(np)) {
			of_node_put(np);
			return true;
		}
	}
	return false;
}

/*
 * A kernel fan request for the hotspot fan assistance on the bound provider
 * @dev: refused (-EPERM) unless the provider's own device tree node describes
 * the assistance. Handing the fans back (@permille 0) is always allowed.
 */
int asahi_fans_request_described(struct device *dev, unsigned int permille,
				 unsigned int min_step_rpm)
{
	if (permille && !asahi_hotspot_node_described(dev->of_node))
		return -EPERM;
	return macsmc_hwmon_fans_request(dev, permille, min_step_rpm);
}
