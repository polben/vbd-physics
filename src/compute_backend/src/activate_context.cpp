#include "opengl_context.h"

#include "activate_context.h"


ActivateContext::ActivateContext(OpenglContext* contextToActivate)
    : previousContext(glfwGetCurrentContext())
{
    GLFWwindow* targetContext = contextToActivate->getContext();
    glfwMakeContextCurrent(targetContext);
    //std::cout << "context set: " << std::hex << targetContext << std::dec << std::endl;
}

ActivateContext::~ActivateContext()
{
    glfwMakeContextCurrent(previousContext);
    //std::cout << "context reset: " << std::hex << previousContext << std::dec << std::endl;

}