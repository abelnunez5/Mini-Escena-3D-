#include <SDL3/SDL.h>
#include <GL/glew.h>
#include <iostream>
#include <fstream>
#include <sstream>
#include <vector>
#include <string>

// ImGui
#include "imgui.h"
#include "imgui_impl_sdl3.h"
#include "imgui_impl_opengl3.h"

// Project Headers
#include "Matrix4x4.hpp"
#include "Matrix3x3.hpp"
#include "Quat.hpp"
#include <cmath>
#include "utils/Mesh.hpp"          // Conté la classe Mesh (Cube)
#include "utils/GraphicsUtils.hpp" // Conté helpers per OpenGL

// TODO: Placeholder
class Transform
{
public:
    Vec3 position{ 0,0,0 };
    Vec3 rotationEulerDeg{ 0,0,0 }; // para la UI (grados)
    Vec3 scale{ 1,1,1 };

    Matrix4x4 GetLocalMatrix() const
    {
        auto DegToRad = [](double d) { return d * 3.14159265358979323846 / 180.0; };

        // Pasamos Euler (deg) a rad
        double rx = DegToRad(rotationEulerDeg.x);
        double ry = DegToRad(rotationEulerDeg.y);
        double rz = DegToRad(rotationEulerDeg.z);

        // Quat desde Euler (ZYX)
        Quat q = Quat::FromEulerZYX(rz, ry, rx);

        // FromTRS(t, R, s)
        Matrix3x3 R = q.ToMatrix3x3();
        return Matrix4x4::FromTRS(position, R, scale);
    }
};


class GameObject
{
public:
    std::string name = "GameObject";
    Transform transform;

    GameObject* parent = nullptr;
    std::vector<GameObject*> children;

    Vec3 color{ 1,1,1 }; // para u_Color
	bool drawMesh = true;

    Matrix4x4 GetGlobalMatrix() const
    {
        Matrix4x4 local = transform.GetLocalMatrix();
        if (parent == nullptr) return local;

        // Mglobal = Mparent_global · Mlocal
        return parent->GetGlobalMatrix().Multiply(local);
    }

    void AddChild(GameObject* child)
    {
        if (!child) return;
        child->parent = this;
        children.push_back(child);
    }
};


class Camera
{
public:
    Transform transform;

    double fovXDeg = 90.0;   // FOV horizontal
    double aspect = 16.0 / 9.0;
    double nearPlane = 0.1;
    double farPlane = 100.0;

    Matrix4x4 GetViewMatrix() const
    {
        Matrix4x4 camGlobal = transform.GetLocalMatrix();
        return camGlobal.InverseTR();
    }

    Matrix4x4 GetProjectionMatrix() const
    {
        auto DegToRad = [](double d) { return d * 3.14159265358979323846 / 180.0; };

        double fovXRad = DegToRad(fovXDeg);
        double n = nearPlane;
        double f = farPlane;

        double right = n * tan(fovXRad * 0.5);
        double left = -right;
        double top = right / aspect;
        double bottom = -top;

        Matrix4x4 P; // ya está TODO a 0 automáticamente

        P.At(0, 0) = (2.0 * n) / (right - left);
        P.At(0, 2) = (right + left) / (right - left);

        P.At(1, 1) = (2.0 * n) / (top - bottom);
        P.At(1, 2) = (top + bottom) / (top - bottom);

        P.At(2, 2) = -(f + n) / (f - n);
        P.At(2, 3) = -(2.0 * f * n) / (f - n);

        P.At(3, 2) = -1.0;

        return P;
    }
};





// HELPER: Càrrega de fitxers de text (per Shaders)

std::string LoadShaderFile(const std::string& filepath) {
    std::ifstream file(filepath);
    if (!file.is_open()) {
        std::cerr << "Error: Could not open shader file: " << filepath << std::endl;
        return "";
    }
    std::stringstream buffer;
    buffer << file.rdbuf();
    return buffer.str();
}

// HELPER: Compilació de Shaders

GLuint CompileShader(GLenum type, const std::string& source) {
    const char* srcPtr = source.c_str();
    GLuint shader = glCreateShader(type);
    glShaderSource(shader, 1, &srcPtr, nullptr);
    glCompileShader(shader);

    int success;
    glGetShaderiv(shader, GL_COMPILE_STATUS, &success);
    if (!success) {
        char infoLog[512];
        glGetShaderInfoLog(shader, 512, nullptr, infoLog);
        std::cerr << "ERROR::SHADER::COMPILATION_FAILED\n" << infoLog << std::endl;
    }
    return shader;
}

GLuint CreateShaderProgram(const std::string& vertPath, const std::string& fragPath) {
    std::string vertCode = LoadShaderFile(vertPath);
    std::string fragCode = LoadShaderFile(fragPath);

    if (vertCode.empty() || fragCode.empty()) return 0;

    GLuint vertexShader = CompileShader(GL_VERTEX_SHADER, vertCode);
    GLuint fragmentShader = CompileShader(GL_FRAGMENT_SHADER, fragCode);

    GLuint shaderProgram = glCreateProgram();
    glAttachShader(shaderProgram, vertexShader);
    glAttachShader(shaderProgram, fragmentShader);
    glLinkProgram(shaderProgram);

    int success;
    glGetProgramiv(shaderProgram, GL_LINK_STATUS, &success);
    if (!success) {
        char infoLog[512];
        glGetProgramInfoLog(shaderProgram, 512, nullptr, infoLog);
        std::cerr << "ERROR::PROGRAM::LINKING_FAILED\n" << infoLog << std::endl;
    }

    glDeleteShader(vertexShader);
    glDeleteShader(fragmentShader);
    return shaderProgram;
}


// UI: (TODO)
GameObject* selectedObject = nullptr;

void DrawHierarchyNode(GameObject* node) {
    if (!node) return;

    ImGuiTreeNodeFlags flags = ImGuiTreeNodeFlags_OpenOnArrow | ImGuiTreeNodeFlags_OpenOnDoubleClick;

    if (node == selectedObject)
        flags |= ImGuiTreeNodeFlags_Selected;

    const bool hasChildren = !node->children.empty();

    if (!hasChildren)
    {
        // Leaf
        flags |= ImGuiTreeNodeFlags_Leaf | ImGuiTreeNodeFlags_NoTreePushOnOpen;
        ImGui::TreeNodeEx((void*)(intptr_t)node, flags, "%s", node->name.c_str());
        if (ImGui::IsItemClicked())
            selectedObject = node;
    }
    else
    {
        // Node with children
        bool nodeOpen = ImGui::TreeNodeEx((void*)(intptr_t)node, flags, "%s", node->name.c_str());
        if (ImGui::IsItemClicked())
            selectedObject = node;

        if (nodeOpen)
        {
            for (GameObject* child : node->children)
                DrawHierarchyNode(child);

            ImGui::TreePop();
        }
    }
}

// RENDER (TODO)

void RenderNode(GameObject* node, GLuint shaderProgram, const Matrix4x4& view, const Matrix4x4& proj, Mesh& mesh) {

    if (!node) return;
	Matrix4x4 model = node->GetGlobalMatrix();

    if (node->drawMesh)
    {
        GraphicsUtils::UploadMVP(shaderProgram, model, view, proj);
        GraphicsUtils::UploadColor(shaderProgram, node->color);
        mesh.Draw();
    }

    for (GameObject* child : node->children) {
        RenderNode(child, shaderProgram, view, proj, mesh);
	}
}

// MAIN (TODO)

int main(int argc, char** argv) {
    // 1. Setup SDL & OpenGL
    if (!SDL_Init(SDL_INIT_VIDEO)) {
        std::cerr << "SDL_Init Error: " << SDL_GetError() << std::endl;
        return 1;
    }

    // Configuració de context OpenGL 3.3 Core
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_FLAGS, 0);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_CORE);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 3);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 3);
    SDL_GL_SetAttribute(SDL_GL_DOUBLEBUFFER, 1);
    SDL_GL_SetAttribute(SDL_GL_DEPTH_SIZE, 24);

    SDL_Window* window = SDL_CreateWindow("Project: Mini-Scene 3D", 1280, 720, SDL_WINDOW_OPENGL | SDL_WINDOW_RESIZABLE);
    if (!window) return 1;

    SDL_GLContext glContext = SDL_GL_CreateContext(window);
    SDL_GL_MakeCurrent(window, glContext);
    SDL_GL_SetSwapInterval(1); // VSync

    if (glewInit() != GLEW_OK) return 1;

    glEnable(GL_DEPTH_TEST);

    // 2. Setup ImGui
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO(); (void)io;
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;
    ImGui::StyleColorsDark();
    ImGui_ImplSDL3_InitForOpenGL(window, glContext);
    ImGui_ImplOpenGL3_Init("#version 330");

    // 3. Inicialització de recursos
    Mesh cubeMesh;
    cubeMesh.InitCube();

    // TODO: Assegureu-vos de tenir els fitxers vs.glsl i fs.glsl al mateix nivell de l'executable
    GLuint shaderProgram = CreateShaderProgram("vs.glsl", "fs.glsl");
    if (shaderProgram == 0) std::cerr << "Warning: Shaders not loaded properly." << std::endl;

    // 4. TODO: Preparar escena Inicial
    GameObject* rootObject = new GameObject();
    rootObject->name = "Root";
    rootObject->color = Vec3{ 1,1,1 };
	rootObject->drawMesh = false;

    std::vector<GameObject*> sceneRoots = { rootObject };

    // Crea un cubo hijo 
    GameObject* cube0 = new GameObject();
    cube0->name = "Cube 0";
    cube0->color = Vec3{ 0.8, 0.2, 0.2 };
    cube0->transform.position = Vec3{ 0,0,0 };
    rootObject->AddChild(cube0);

	Camera mainCamera; //TODO: Inicialitzar la càmera
    mainCamera.transform.position = Vec3{ 0, 0, 5 };
    mainCamera.fovXDeg = 90.0;
    mainCamera.nearPlane = 0.1;
    mainCamera.farPlane = 100.0;

	// 5. Loop Principal
    bool running = true;
    while (running) {
        //  INPUT 
        SDL_Event event;
        while (SDL_PollEvent(&event)) {
            ImGui_ImplSDL3_ProcessEvent(&event);
            if (event.type == SDL_EVENT_QUIT) running = false;
            if (event.type == SDL_EVENT_WINDOW_CLOSE_REQUESTED && event.window.windowID == SDL_GetWindowID(window)) running = false;
        }

        //  UPDATE UI 
        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplSDL3_NewFrame();
        ImGui::NewFrame();

        // UI: Jerarquia
        ImGui::Begin("Hierarchy");
        if (ImGui::Button("Add Object to Root")) 
        {
			//TODO: Afegir un nou GameObject a l'arrel de l'escena

            static int counter = 1;

            GameObject* go = new GameObject();
            go->name = "Cube " + std::to_string(counter++);
            go->color = Vec3{ 0.2, 0.8, 0.2 };
            go->transform.position = Vec3{ (double)(counter - 1) * 2.0, 0, 0 };

            rootObject->AddChild(go);
        }
        ImGui::Separator();
        for (auto* obj : sceneRoots) DrawHierarchyNode(obj);
        ImGui::End();

        // UI: Inspector
        ImGui::Begin("Inspector");
        if (selectedObject)
        {
            ImGui::Text("Selected: %s", selectedObject->name.c_str());
            ImGui::Separator();

            // POSITION
            float pos[3] = {
                (float)selectedObject->transform.position.x,
                (float)selectedObject->transform.position.y,
                (float)selectedObject->transform.position.z
            };
            if (ImGui::DragFloat3("Position", pos, 0.1f))
                selectedObject->transform.position = Vec3{ pos[0], pos[1], pos[2] };

            // ROTATION (Euler degrees)
            float rot[3] = {
                (float)selectedObject->transform.rotationEulerDeg.x,
                (float)selectedObject->transform.rotationEulerDeg.y,
                (float)selectedObject->transform.rotationEulerDeg.z
            };
            if (ImGui::DragFloat3("Rotation (deg)", rot, 1.0f))
                selectedObject->transform.rotationEulerDeg = Vec3{ rot[0], rot[1], rot[2] };

            // SCALE
            float scl[3] = {
                (float)selectedObject->transform.scale.x,
                (float)selectedObject->transform.scale.y,
                (float)selectedObject->transform.scale.z
            };
            if (ImGui::DragFloat3("Scale", scl, 0.05f))
            {
                // Evita escala 0
                if (scl[0] < 0.001f) scl[0] = 0.001f;
                if (scl[1] < 0.001f) scl[1] = 0.001f;
                if (scl[2] < 0.001f) scl[2] = 0.001f;

                selectedObject->transform.scale = Vec3{ scl[0], scl[1], scl[2] };
            }

            if (ImGui::Button("Reset Transform"))
            {
                selectedObject->transform.position = Vec3{ 0,0,0 };
                selectedObject->transform.rotationEulerDeg = Vec3{ 0,0,0 };
                selectedObject->transform.scale = Vec3{ 1,1,1 };
            }

            ImGui::Separator();

            if (ImGui::Button("Add Child"))
            {
                static int childCounter = 1;
                GameObject* child = new GameObject();
                child->name = "Child " + std::to_string(childCounter++);
                child->color = Vec3{ 0.2, 0.2, 0.8 };
                child->transform.position = Vec3{ 0, 0, 1 }; // local

                selectedObject->AddChild(child);
            }
        }
        else
        {
            ImGui::Text("Select an object from Hierarchy.");
        }
        ImGui::End();

        // UI: Camera
        ImGui::Begin("Camera Settings");
        //  Camera transform 
        float cPos[3] = {
            (float)mainCamera.transform.position.x,
            (float)mainCamera.transform.position.y,
            (float)mainCamera.transform.position.z
        };

        if (ImGui::DragFloat3("Cam Position", cPos, 0.1f))
        {
            mainCamera.transform.position = Vec3{ cPos[0], cPos[1], cPos[2] };
        }

        float cRot[3] = {
            (float)mainCamera.transform.rotationEulerDeg.x,
            (float)mainCamera.transform.rotationEulerDeg.y,
            (float)mainCamera.transform.rotationEulerDeg.z
        };

        if (ImGui::DragFloat3("Cam Rotation (deg)", cRot, 1.0f))
        {
            mainCamera.transform.rotationEulerDeg = Vec3{ cRot[0], cRot[1], cRot[2] };
        }

        // Camera params
        float fov = (float)mainCamera.fovXDeg;
        if (ImGui::DragFloat("FOV X (deg)", &fov, 0.5f, 10.0f, 170.0f))
        {
            mainCamera.fovXDeg = fov;
        }

        float nearP = (float)mainCamera.nearPlane;
        float farP = (float)mainCamera.farPlane;

        if (ImGui::DragFloat("Near", &nearP, 0.01f, 0.01f, 10.0f)) mainCamera.nearPlane = nearP;
        if (ImGui::DragFloat("Far", &farP, 0.1f, 1.0f, 1000.0f)) mainCamera.farPlane = farP;

        // Safety clamp (evita near<=0 o far<=near)
        if (mainCamera.nearPlane < 0.01) mainCamera.nearPlane = 0.01;
        if (mainCamera.farPlane <= mainCamera.nearPlane + 0.01)
            mainCamera.farPlane = mainCamera.nearPlane + 0.01;

        ImGui::End();

        // RENDER 
        int w, h;
        SDL_GetWindowSize(window, &w, &h);
        glViewport(0, 0, w, h);
		if (h > 0) mainCamera.aspect = (double)w / (double)h;

        glClearColor(0.1f, 0.1f, 0.15f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

        if (shaderProgram != 0) {
            glUseProgram(shaderProgram);

            // TODO: Càlculs de Càmera (View i Projection)
			Matrix4x4 view = mainCamera.GetViewMatrix();
			Matrix4x4 proj = mainCamera.GetProjectionMatrix();

			// TODO: Recorregut de l'escena i renderitzat (RenderNode)
            for (GameObject* obj : sceneRoots) {
                RenderNode(obj, shaderProgram, view, proj, cubeMesh);
            }
        }


        ImGui::Render();
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
        SDL_GL_SwapWindow(window);
    }

    // Cleanup
    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplSDL3_Shutdown();
    ImGui::DestroyContext();
    glDeleteProgram(shaderProgram);
    SDL_GL_DestroyContext(glContext);
    SDL_DestroyWindow(window);
    SDL_Quit();

    return 0;
}