import QtQuick
import QtQuick.Controls
import QtQuick.Controls.Material
import QtQuick.Layouts
// import QtQuick.VirtualKeyboard
import Ros2
import "components"

ApplicationWindow {
  id: page
  title: "Erdferkel HMI"
  color: "#101821"
  width: 1024
  height: 600

  Component.onCompleted: {
  // Initialize ROS with the given name. The command line args are passed by the plugin
  // Optionally, you can call init with a string list ["arg1", "arg2"] after the name to use those
  // args instead of the ones supplied by the command line.
  Ros2.init("ora_hmi")
  }

  TfTransform {
    id: tfTransform
    enabled: true // This is the default, if false no updates will be received
    sourceFrame: "base_link"
    targetFrame: "odom"
  }

  property var position: tfTransform.translation

  property real cmdVelX: cmdVelSubscriber.message?.twist?.linear?.x ?? 0.0
  property real actVelX: odomSubscriber.message?.twist?.twist?.linear?.x ?? 0.0

  Subscription {
    id: cmdVelSubscriber
    topic: "/diff_cont/cmd_vel"
  }

  Subscription {
    id: odomSubscriber
    topic: "/diff_cont/odom"
  }

  // Helper functions to print the translation and rotation of the transform
  function printVector3(pos) {
    return "x: " + pos.x.toFixed(3) + "\ny: " + pos.y.toFixed(3) + "\nz: " + pos.z.toFixed(3)
  }

  function printRotation(q) {
    return "w: " + q.w.toFixed(4) + "\nx: " + q.x.toFixed(4) + "\ny: " + q.y.toFixed(4) + "\nz: " + q.z.toFixed(4)
  }

  function extractYaw(q) {
    return Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
  }
  
  GridLayout {
    id: grid
    anchors.leftMargin: 20
    anchors.rightMargin: 20
    anchors.fill: parent
    columns: 2
    rows: 3

    Canvas {
      Layout.row: 0
      Layout.column: 0
      Layout.fillHeight: true
      Layout.fillWidth: true
      Layout.margins: 4
      Layout.preferredWidth: grid.width / 2

      onPaint: {
        var ctx = getContext("2d")
        ctx.resetTransform()
        ctx.fillStyle = "#192531"
        ctx.fillRect(0, 0, width, height)
        var posX = ((width / 2) + tfTransform.translation.x * width / 120)
        var posY = ((height / 2) - tfTransform.translation.y * height / 110)
        ctx.save()
        ctx.translate(posX, posY)
        ctx.rotate(1.57 - extractYaw(tfTransform.rotation))
        ctx.beginPath()
        ctx.fillStyle = "rgb(255, 0, 0)"
        ctx.lineTo(8, 2)
        ctx.lineTo(-8, 2)
        ctx.lineTo(0, -6)
        ctx.closePath()
        ctx.fill()
        ctx.fillStyle = "rgb(0, 0, 255)"
        ctx.fillRect(-8, 2, 16, 4)
        ctx.restore() // Restore untransformed state
        ctx.translate(width / 2, height / 2)
        ctx.fillStyle = "rgb(0, 0, 0)"
        ctx.fillRect(-2, -2, 4, 4)
      }

      Timer {
        interval: 32; running: true; repeat: true
        onTriggered: parent.requestPaint()
      }
    }

    ColumnLayout {
      Layout.column: 0
      Layout.row: 1
      Layout.preferredWidth: grid.width / 2

      RowLayout {
        Layout.alignment: Qt.AlignLeft
        Layout.leftMargin: 4
        Layout.rightMargin: 4

        DynamicCard {
          Layout.preferredHeight: 100
          Layout.preferredWidth: grid.width / 8
          entries: [
            { title: "Position", text: printVector3(position) }
          ]
        }

        DynamicCard {
          Layout.preferredHeight: 100
          Layout.preferredWidth: grid.width / 8
          entries : [
            { title: "Orientation", text: printRotation(tfTransform.rotation)}
          ]
        }

        DynamicCard {
          Layout.preferredHeight: 100
          Layout.preferredWidth: grid.width / 4
          entries : [
            { title: "cmd_vel", text: page.cmdVelX.toFixed(3) + " m/s"},
            { title: "actual vel", text: page.actVelX.toFixed(3)+ " m/s"}
          ]
        }
      }

      Text {
        color: "white"
        function pad(val) {
          return val < 10 ? '0' + val : val
        }

        function printDateTime(d) {
          return pad(d.getDate()) + "." + pad(d.getMonth() + 1) + "." + d.getYear()
              + " " + pad(d.getHours()) + ":" + pad(d.getMinutes())
              + ":" + pad(d.getSeconds()) + "." + d.getMilliseconds()
        }

        text: "Last update: " + printDateTime(tfTransform.message.header.stamp.toJSDate())
      }
    }
  }


  // InputPanel {
  //     id: inputPanel
  //     property bool showKeyboard :  active
  //     y: showKeyboard ? parent.height - height : parent.height
  //     Behavior on y {
  //         NumberAnimation {
  //             duration: 200
  //             easing.type: Easing.InOutQuad
  //         }
  //     }
  //     anchors.leftMargin: Constants.width/10
  //     anchors.rightMargin: Constants.width/10
  //     anchors.left: parent.left
  //     anchors.right: parent.right
  // }
}

