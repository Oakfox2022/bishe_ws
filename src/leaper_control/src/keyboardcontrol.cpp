#include <termios.h>
#include <unistd.h>
#include <fcntl.h>
#include <vector>

#include <string>
#include "rclcpp/rclcpp.hpp"
#include "utils/state.hpp"
#include <std_msgs/msg/string.hpp>

class KeyboardControl : public rclcpp::Node
{
public:
    KeyboardControl() : Node("keyboardcontrol")
    {
        pubKey = this->create_publisher<std_msgs::msg::String>("/key", 10);

        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(8),   //125Hz（由键盘回报率决定）
            std::bind(&KeyboardControl::timerCallback, this)
        );

        setNonBlockingTerminal();
    }

    ~KeyboardControl()
    {
        resetTerminal();
    }

private:
    void timerCallback()
    {
        char c = getcharNonBlocking();
        if (c != 0)
        {
            processKey(c);

            std_msgs::msg::String msg;
            msg.data = Keyvalue;
            pubKey->publish(msg);
            RCLCPP_INFO(this->get_logger(), "%s", Keyvalue.c_str());
        }
        else
        {
            Keyvalue = "none";
            std_msgs::msg::String msg;
            msg.data = Keyvalue;
            pubKey->publish(msg);
        }
    }

    char getcharNonBlocking()
    {
        char c = 0;
        int r = read(STDIN_FILENO, &c, 1);
        if (r > 0)
            return c;
        return 0;
    }

    void processKey(char key)
    {
        switch (key)
        {
        case 'q':
            Keyvalue = "q";
            break;
        case 'w':
            Keyvalue = "w";
            break;
        case 'e':
            Keyvalue = "e";
            break;
        case 'r':
            Keyvalue = "r";
            break;
        case 't':
            Keyvalue = "t";
            break;
        case 'y':
            Keyvalue = "y";
            break;
        case 'u':
            Keyvalue = "u";
            break;
        case 'i':
            Keyvalue = "i";
            break;
        case 'o':
            Keyvalue = "o";
            break;
        case 'p':
            Keyvalue = "p";
            break;
        case 'a':
            Keyvalue = "a";
            break;
        case 's':
            Keyvalue = "s";
            break;
        case 'd':
            Keyvalue = "d";
            break;
        case 'f':
            Keyvalue = "f";
            break;
        case 'g':
            Keyvalue = "g";
            break;
        case 'h':
            Keyvalue = "h";
            break;
        case 'j':
            Keyvalue = "j";
            break;
        case 'k':
            Keyvalue = "k";
            break;
        case 'l':
            Keyvalue = "l";
            break;
        case 'z':
            Keyvalue = "z";
            break;
        case 'x':
            Keyvalue = "x";
            break;
        case 'c':
            Keyvalue = "c";
            break;
        case 'v':
            Keyvalue = "v";
            break;
        case 'b':
            Keyvalue = "b";
            break;
        case 'n':
            Keyvalue = "n";
            break;
        case 'm':
            Keyvalue = "m";
            break;

        case '1':
            Keyvalue = "1";
            break;
        case '2':
            Keyvalue = "2";
            break;
        case '3':
            Keyvalue = "3";
            break;
        case '4':
            Keyvalue = "4";
            break;
        case '5':
            Keyvalue = "5";
            break;
        case '6':
            Keyvalue = "6";
            break;
        case '7':
            Keyvalue = "7";
            break;
        case '8':
            Keyvalue = "8";
            break;
        case '9':
            Keyvalue = "9";
            break;
        case '0':
            Keyvalue = "0";
            break;
            
        default:
            break;
        }
    }

    void setNonBlockingTerminal()
    {
        tcgetattr(STDIN_FILENO, &orig_termios_);
        termios new_termios = orig_termios_;
        new_termios.c_lflag &= ~(ICANON | ECHO);
        tcsetattr(STDIN_FILENO, TCSANOW, &new_termios);

        fcntl(STDIN_FILENO, F_SETFL, O_NONBLOCK);
    }

    void resetTerminal()
    {
        tcsetattr(STDIN_FILENO, TCSANOW, &orig_termios_);
    }

private:
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pubKey;
    rclcpp::TimerBase::SharedPtr timer_;
    RobotState *states = new RobotState(); // 机器人状态接收

    std::string Keyvalue;

    termios orig_termios_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<KeyboardControl>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}