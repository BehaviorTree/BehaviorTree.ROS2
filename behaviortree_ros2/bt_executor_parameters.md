# Bt Server Parameters

Default Config
```yaml
bt_server:
  ros__parameters:
    action_name: bt_execution
    behavior_trees: []
    groot2_bind_address: '*'
    groot2_port: 1667
    plugins: []
    ros_plugins_timeout: 1000
    tick_frequency: 100

```

## action_name

The name the Action Server takes requests from

* Type: `string`
* Default Value: "bt_execution"
* Read only: True

## tick_frequency

Frequency in Hz to tick() the Behavior tree at

* Type: `int`
* Default Value: 100
* Read only: True

*Constraints:*
 - parameter must be within bounds 1

## groot2_port

Server port value to publish Groot2 messages on

* Type: `int`
* Default Value: 1667
* Read only: True

*Constraints:*
 - parameter must be within bounds 1

## groot2_bind_address

Interface the Groot2 publisher listens on: an IPv4 address ("127.0.0.1" for local connections only), an interface name, or "*" for all interfaces. The Groot2 protocol has no authentication. Needs BehaviorTree.CPP 4.11 or newer; older versions always listen on all interfaces.

* Type: `string`
* Default Value: "*"
* Read only: True

## plugins

List of 'package_name/subfolder' containing BehaviorTree plugins to load into the factory

* Type: `string_array`
* Default Value: {}

*Constraints:*
 - contains no duplicates

## ros_plugins_timeout

Timeout (ms) used in BT::RosNodeParams

* Type: `int`
* Default Value: 1000

*Constraints:*
 - parameter must be within bounds 1

## behavior_trees

List of 'package_name/subfolder' containing SubTrees to load into the BehaviorTree factory

* Type: `string_array`
* Default Value: {}

*Constraints:*
 - contains no duplicates
