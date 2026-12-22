#include <windows.h>
#include <vulkan/vulkan.h>
#include "game.h"
#include <fstream>
#include <stdexcept>
#include <array>
#include <cstring>
#include <sstream>
namespace astra {
namespace {
void require(bool ok,const char* why){ if(!ok) throw std::runtime_error(why); }
void check(VkResult r,const char* call){
    if(r!=VK_SUCCESS) throw std::runtime_error(std::string(call)+" failed, VkResult="+std::to_string(r));
}
#define VK(f) check(f,#f)
constexpr auto hdr=VK_FORMAT_R16G16B16A16_SFLOAT;
constexpr auto zfmt=VK_FORMAT_D32_SFLOAT;
constexpr auto sampled=VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
constexpr auto colorTarget=VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
constexpr auto depthTarget=VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL;
constexpr auto src=VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,dst=VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
constexpr auto undefined=VK_IMAGE_LAYOUT_UNDEFINED;
constexpr uint32_t cubeSize=256,cubeLevels=9;
struct Buffer {VkBuffer b{};VkDeviceMemory mem{};void* map{};VkDeviceSize size{},allocation{};};
struct Image {
    VkImage image{};VkDeviceMemory mem{};VkImageView view{},slice[6]{};
    uint32_t w{},h{},layers=1,mips=1;bool z=false;VkDeviceSize allocation{};
};
struct Uniform {
    Matrix vp[28],objects[37];
    Vec4 eye[28],right[28],up[28],front[28];
    Vec4 light,car,params,sun,screen,vehicle[4],plane,control,tread[4];
};
struct Pair {int view,object;};
struct Batch { uint32_t first,count; int offset; Vec3 center;float radius,nearD,farD;bool shadow;};
struct Slot {
    VkCommandBuffer cmd{};VkSemaphore ready{};VkFence fence{};VkDescriptorSet set{};
    VkQueryPool stamps{};bool timed=false;
    Buffer uniform,dynamicV,dynamicI,ui;
};
enum Pipe { Shadow, Scene, Probe, Trace, Transparent, EffectsPass, Sky, ProbeSky, Glow, Post, Hud, Visibility, PipeCount };
VKAPI_ATTR VkBool32 VKAPI_CALL report(VkDebugUtilsMessageSeverityFlagBitsEXT,
    VkDebugUtilsMessageTypeFlagsEXT,const VkDebugUtilsMessengerCallbackDataEXT* d,void*){
    logLine(std::string("Validation: ")+d->pMessage);return VK_FALSE;
}
template<class T,class F> std::vector<T> enumerate(F fn){
    uint32_t n=0;VK(fn(&n,nullptr));std::vector<T> a(n);VK(fn(&n,a.data()));return a;
}
}
struct Renderer {
    HWND window{};bool bench=false,srgb=false,canCapture=false,dirty=false,refresh=true;
    uint32_t shadowSize=2048,faces=2,face[4]{},frame=0;
    VkInstance instance{};VkDebugUtilsMessengerEXT messenger{};VkSurfaceKHR surface{};
    VkPhysicalDevice gpu{};VkPhysicalDeviceProperties props{};VkDevice device{};
    uint32_t family{};VkQueue queue{};VkSwapchainKHR chain{};
    VkFormat format{};VkPresentModeKHR mode{};VkExtent2D extent{};
    std::vector<Image> backs;
    std::vector<VkSemaphore> done;
    VkCommandPool pool{};VkCommandBuffer cmd{};Slot slots[2]{};
    VkDescriptorSetLayout setLayout{};VkDescriptorPool descriptorPool{};VkPipelineLayout layout{};
    VkPipeline pipelines[PipeCount]{};
    VkSampler linear{},comparison{},repeat{},nearest{};
    Image scene,depth,glow,shadows,cubes[4],mirror,mirrorZ,guide,cubeDepth,noise,multiScene,multiDepth;
    VkSampleCountFlagBits samples=VK_SAMPLE_COUNT_1_BIT;
    Buffer vertices,indices,visibility,readback,water;
    Track track;
    std::vector<Batch> batches;
    Batch body[4]{},glass[4]{},wheel[4]{},caliper[4]{};
#include "ray.inl"
    Uniform u{};
    void init(){
        const char* layers[]={"VK_LAYER_KHRONOS_validation"};
        const char* ext[]={"VK_KHR_surface","VK_KHR_win32_surface","VK_EXT_debug_utils"};
        bool validation=false;
#ifdef _DEBUG
        for(const auto& l:enumerate<VkLayerProperties>(vkEnumerateInstanceLayerProperties))
            if(!strcmp(l.layerName,layers[0])) validation=true;
#endif
        VkApplicationInfo app{VK_STRUCTURE_TYPE_APPLICATION_INFO};
        app.pApplicationName="Astra";app.apiVersion=VK_API_VERSION_1_3;
        VkInstanceCreateInfo ci{VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO};
        ci.pApplicationInfo=&app;ci.enabledExtensionCount=validation?3:2;ci.ppEnabledExtensionNames=ext;
        ci.enabledLayerCount=validation?1:0;ci.ppEnabledLayerNames=layers;
        VK(vkCreateInstance(&ci,nullptr,&instance));
        if(validation){
            VkDebugUtilsMessengerCreateInfoEXT d{VK_STRUCTURE_TYPE_DEBUG_UTILS_MESSENGER_CREATE_INFO_EXT};
            d.messageSeverity=VK_DEBUG_UTILS_MESSAGE_SEVERITY_WARNING_BIT_EXT|VK_DEBUG_UTILS_MESSAGE_SEVERITY_ERROR_BIT_EXT;
            d.messageType=7;d.pfnUserCallback=report;
            auto fn=reinterpret_cast<PFN_vkCreateDebugUtilsMessengerEXT>(vkGetInstanceProcAddr(instance,"vkCreateDebugUtilsMessengerEXT"));
            if(fn) VK(fn(instance,&d,nullptr,&messenger));
            logLine("Khronos validation active");
        }
        VkWin32SurfaceCreateInfoKHR win{VK_STRUCTURE_TYPE_WIN32_SURFACE_CREATE_INFO_KHR};
        win.hwnd=window;win.hinstance=GetModuleHandle(nullptr);
        VK(vkCreateWin32SurfaceKHR(instance,&win,nullptr,&surface));
        int score=0;
        for(auto g:enumerate<VkPhysicalDevice>([&](auto n,auto p){return vkEnumeratePhysicalDevices(instance,n,p);})){
            VkPhysicalDeviceProperties pr;vkGetPhysicalDeviceProperties(g,&pr);
            VkPhysicalDeviceVulkan13Features ft{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_3_FEATURES};
            VkPhysicalDeviceFeatures2 features{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2,&ft};
            vkGetPhysicalDeviceFeatures2(g,&features);
            if(pr.apiVersion<VK_API_VERSION_1_3||!ft.dynamicRendering||!ft.maintenance4||
               !ft.shaderDemoteToHelperInvocation||!features.features.samplerAnisotropy)continue;
            uint32_t n=0;vkGetPhysicalDeviceQueueFamilyProperties(g,&n,nullptr);
            std::vector<VkQueueFamilyProperties> q(n);vkGetPhysicalDeviceQueueFamilyProperties(g,&n,q.data());
            for(uint32_t i=0;i<n;++i){
                VkBool32 present;VK(vkGetPhysicalDeviceSurfaceSupportKHR(g,i,surface,&present));
                int s=pr.deviceType==VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU?2:1;
                if((q[i].queueFlags&3)==3 && present && s>score) {gpu=g;family=i;props=pr;score=s;stampBits=q[i].timestampValidBits;}
            }
        }
        require(gpu!=nullptr,"Need Vulkan 1.3, dynamic rendering, maintenance4, shader demote, anisotropic filtering and graphics/present queue");
        float priority=1;
        VkDeviceQueueCreateInfo q{VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO};
        q.queueFamilyIndex=family;q.queueCount=1;q.pQueuePriorities=&priority;
        VkPhysicalDeviceFeatures base{};base.samplerAnisotropy=VK_TRUE;
        VkPhysicalDeviceVulkan13Features f{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_3_FEATURES};
        f.dynamicRendering=f.maintenance4=f.shaderDemoteToHelperInvocation=VK_TRUE;
        VkDeviceCreateInfo d{VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO,&f};
        d.queueCreateInfoCount=1;d.pQueueCreateInfos=&q;d.pEnabledFeatures=&base;
        configure(d,f);
        vkGetDeviceQueue(device,family,0,&queue);
        VkCommandPoolCreateInfo pc{VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO};
        pc.flags=VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;pc.queueFamilyIndex=family;
        VK(vkCreateCommandPool(device,&pc,nullptr,&pool));
        for(auto& slot:slots){
            VkCommandBufferAllocateInfo ai{VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO};
            ai.commandPool=pool;ai.commandBufferCount=1;
            VK(vkAllocateCommandBuffers(device,&ai,&slot.cmd));
            VkSemaphoreCreateInfo si{VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO};
            VK(vkCreateSemaphore(device,&si,nullptr,&slot.ready));
            VkFenceCreateInfo fi{VK_STRUCTURE_TYPE_FENCE_CREATE_INFO};fi.flags=VK_FENCE_CREATE_SIGNALED_BIT;
            VK(vkCreateFence(device,&fi,nullptr,&slot.fence));
            if(stampBits){
                VkQueryPoolCreateInfo qc{VK_STRUCTURE_TYPE_QUERY_POOL_CREATE_INFO};qc.queryCount=4;qc.queryType=VK_QUERY_TYPE_TIMESTAMP;
                VK(vkCreateQueryPool(device,&qc,nullptr,&slot.stamps));
            }
            slot.uniform=buffer(sizeof(Uniform),VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT);
        }
        visibility=buffer(16,VK_BUFFER_USAGE_STORAGE_BUFFER_BIT);memset(visibility.map,0,16);
    }
    VkDeviceMemory memory(VkMemoryRequirements req,VkMemoryPropertyFlags flags,bool addressable=false){
        VkPhysicalDeviceMemoryProperties mp;vkGetPhysicalDeviceMemoryProperties(gpu,&mp);
        for(uint32_t i=0;i<mp.memoryTypeCount;++i)
            if((req.memoryTypeBits&(1u<<i)) && (mp.memoryTypes[i].propertyFlags&flags)==flags){
                VkMemoryAllocateInfo a{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
                VkMemoryAllocateFlagsInfo extra{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_FLAGS_INFO};
                if(addressable){extra.flags=VK_MEMORY_ALLOCATE_DEVICE_ADDRESS_BIT;a.pNext=&extra;}
                a.allocationSize=req.size;a.memoryTypeIndex=i;
                VkDeviceMemory m;VK(vkAllocateMemory(device,&a,nullptr,&m));allocated+=req.size;return m;
            }
        throw std::runtime_error("No suitable Vulkan memory type");
    }
    Buffer buffer(VkDeviceSize size,VkBufferUsageFlags usage,bool host=true){
        Buffer b;b.size=size;
        VkBufferCreateInfo c{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
        c.size=size;c.usage=usage;
        VK(vkCreateBuffer(device,&c,nullptr,&b.b));
        VkMemoryRequirements req;vkGetBufferMemoryRequirements(device,b.b,&req);
        try {
        b.mem=memory(req,host?VK_MEMORY_PROPERTY_HOST_COHERENT_BIT|VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT:VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT,(usage&VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT)!=0);
        b.allocation=req.size;
        VK(vkBindBufferMemory(device,b.b,b.mem,0));
        if(host) VK(vkMapMemory(device,b.mem,0,size,0,&b.map));
        return b;
        }catch(...){drop(b);throw;}
    }
    void drop(Buffer& b){
        allocated-=b.allocation;
        if(b.map)vkUnmapMemory(device,b.mem);
        vkDestroyBuffer(device,b.b,nullptr);vkFreeMemory(device,b.mem,nullptr);b={};
    }
    void drop(Image& im){
        allocated-=im.allocation;
        for(auto v:im.slice)vkDestroyImageView(device,v,nullptr);
        vkDestroyImageView(device,im.view,nullptr);
        if(im.mem){vkDestroyImage(device,im.image,nullptr);vkFreeMemory(device,im.mem,nullptr);}
        im={};
    }
    VkImageView makeView(Image& im,VkFormat fmt,int slice=-1){
        VkImageViewCreateInfo c{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
        c.format=fmt;c.image=im.image;
        c.viewType=slice>=0||im.layers==1?VK_IMAGE_VIEW_TYPE_2D:im.layers==6?VK_IMAGE_VIEW_TYPE_CUBE:VK_IMAGE_VIEW_TYPE_2D_ARRAY;
        c.subresourceRange={VkImageAspectFlags(im.z?VK_IMAGE_ASPECT_DEPTH_BIT:VK_IMAGE_ASPECT_COLOR_BIT),0,slice>=0?1:im.mips,
                            uint32_t(std::max(slice,0)),slice>=0?1:im.layers};
        VkImageView v;VK(vkCreateImageView(device,&c,nullptr,&v));return v;
    }
    Image image(uint32_t w,uint32_t h,VkFormat fmt,uint32_t n=1,uint32_t m=1,VkSampleCountFlagBits count=VK_SAMPLE_COUNT_1_BIT){
        Image im;im.w=w;im.h=h;im.layers=n;im.mips=m;im.z=fmt==zfmt;
        VkImageCreateInfo c{VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO};
        c.flags=n==6?VK_IMAGE_CREATE_CUBE_COMPATIBLE_BIT:0;
        c.imageType=VK_IMAGE_TYPE_2D;c.format=fmt;c.extent={w,h,1};c.mipLevels=m;c.arrayLayers=n;
        c.samples=count;
        c.usage=(count==1?VK_IMAGE_USAGE_SAMPLED_BIT:VK_IMAGE_USAGE_TRANSIENT_ATTACHMENT_BIT)|
            (im.z?VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT:VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT);
        if(m>1)c.usage|=VK_IMAGE_USAGE_TRANSFER_SRC_BIT|VK_IMAGE_USAGE_TRANSFER_DST_BIT;
        VK(vkCreateImage(device,&c,nullptr,&im.image));
        VkMemoryRequirements req;vkGetImageMemoryRequirements(device,im.image,&req);
        try{
        im.mem=memory(req,VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);im.allocation=req.size;
        VK(vkBindImageMemory(device,im.image,im.mem,0));
        im.view=makeView(im,fmt);
        if(n>1)for(uint32_t k=0;k<n;++k)im.slice[k]=makeView(im,fmt,k);
        return im;
        }catch(...){if(!im.mem)vkDestroyImage(device,im.image,nullptr);drop(im);throw;}
    }
    void barrier(const Image& im,VkImageLayout from,VkImageLayout to,uint32_t layer=0,uint32_t count=VK_REMAINING_ARRAY_LAYERS,
                 uint32_t level=0,uint32_t mips=VK_REMAINING_MIP_LEVELS){
        VkImageMemoryBarrier b{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER};
        b.image=im.image;b.oldLayout=from;b.newLayout=to;
        b.subresourceRange={VkImageAspectFlags(im.z?VK_IMAGE_ASPECT_DEPTH_BIT:VK_IMAGE_ASPECT_COLOR_BIT),level,mips,layer,count};
        b.srcQueueFamilyIndex=b.dstQueueFamilyIndex=VK_QUEUE_FAMILY_IGNORED;
        b.srcAccessMask=from==undefined?0:VK_ACCESS_MEMORY_WRITE_BIT;
        b.dstAccessMask=VK_ACCESS_MEMORY_READ_BIT|VK_ACCESS_MEMORY_WRITE_BIT;
        vkCmdPipelineBarrier(cmd,VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,0,0,nullptr,0,nullptr,1,&b);
    }
    void genMips(Image& im,uint32_t layer,VkImageLayout from){
        barrier(im,from,src,layer,1,0,1);
        barrier(im,undefined,dst,layer,1,1);
        int w=int(im.w);
        for(uint32_t l=1;l<im.mips;++l){
            VkImageBlit blit{{VK_IMAGE_ASPECT_COLOR_BIT,l-1,layer,1},{{},{w,w,1}},
                             {VK_IMAGE_ASPECT_COLOR_BIT,l,layer,1},{{},{w/2,w/2,1}}};
            vkCmdBlitImage(cmd,im.image,src,im.image,dst,1,&blit,VK_FILTER_LINEAR);
            barrier(im,dst,src,layer,1,l,1);w/=2;
        }
        barrier(im,src,sampled,layer,1);
    }
    void upload(){
        World world;buildWorld(track,world);
        size_t nv=0,ni=0;
        auto batch=[&](const Chunk& c){
            const auto& m=c.mesh;
            Vec3 lo{1e6f,1e6f,1e6f},hi=-lo;
            for(const auto& v:m.v){
                lo={std::min(lo.x,v.p.x),std::min(lo.y,v.p.y),std::min(lo.z,v.p.z)};
                hi={std::max(hi.x,v.p.x),std::max(hi.y,v.p.y),std::max(hi.z,v.p.z)};
            }
            Batch b{uint32_t(ni),uint32_t(m.i.size()),int(nv),(hi+lo)*.5f,length(hi-lo)*.5f,c.nearDist,c.farDist,c.shadow};
            nv+=m.v.size();ni+=m.i.size();return b;
        };
        for(auto& c:world)if(!c.mesh.i.empty()) batches.push_back(batch(c));
        Chunk car[16];
        for(int id=0;id<4;id++){
            auto m=car+id*4;
            if(id)buildRival(id,m[0].mesh,m[1].mesh,m[2].mesh,m[3].mesh);
            else buildCar(m[0].mesh,m[1].mesh,m[2].mesh,m[3].mesh);
            body[id]=batch(m[0]);glass[id]=batch(m[1]);wheel[id]=batch(m[2]);caliper[id]=batch(m[3]);
        }
        // Exclude the duplicate far tree LOD and wire cutout sheets. Leaves are solid geometry.
        std::vector<uint32_t> reflected;
        if(stats.rt){
            uint32_t offset=0;
            for(const auto& c:world){
                auto& m=c.mesh;if(m.i.empty())continue;
                if(c.nearDist==0)for(size_t k=0;k<m.i.size();k+=3){
                    if(m.v[m.i[k]].mat==Net)continue;
                    for(int j=0;j<3;j++)reflected.push_back(m.i[k+j]+offset);
                }
                offset+=uint32_t(m.v.size());
            }
        }
        logLine("Scene: "+std::to_string(nv)+" vertices, "+std::to_string(ni/3)+" triangles, "+std::to_string(batches.size())+" batches");
        size_t vb=nv*sizeof(Vertex),ib=(ni+reflected.size())*4;
        VkBufferUsageFlags usage=VK_BUFFER_USAGE_TRANSFER_DST_BIT;
        if(stats.rt){
            require(std::max(vb,ib)<=props.limits.maxStorageBufferRange,"RT MESH STORAGE LIMIT");
            usage|=VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT|VK_BUFFER_USAGE_STORAGE_BUFFER_BIT|VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_BUILD_INPUT_READ_ONLY_BIT_KHR;
        }
        vertices=buffer(vb,VK_BUFFER_USAGE_VERTEX_BUFFER_BIT|usage,false);
        indices=buffer(ib,VK_BUFFER_USAGE_INDEX_BUFFER_BIT|usage,false);
        // 10 cm lattice, plus a zero border row. Identical field to the tyre samples.
        int rows=int(track.length*10)+3;
        water=buffer(109ull*rows*sizeof(float),VK_BUFFER_USAGE_STORAGE_BUFFER_BIT);
        auto field=static_cast<float*>(water.map);
        for(int y=0;y<rows;y++){
            Road r=track.at(y*.1f);
            for(int x=0;x<109;x++)*field++=Track::wetSection(r.s)?Track::waterDepth(r,(x-54)*.1f):0;
        }
        constexpr size_t side=512,ns=side*side*4;
        staging=buffer(vb+ib+ns,VK_BUFFER_USAGE_TRANSFER_SRC_BIT);
        auto p=static_cast<uint8_t*>(staging.map);
        size_t a=0,b=vb;
        auto copy=[&](Mesh& m){
            if(m.i.empty())return;
            size_t x=m.v.size()*sizeof(Vertex),y=m.i.size()*4;
            for(auto& index:m.i)index+=uint32_t(a/sizeof(Vertex));
            memcpy(p+a,m.v.data(),x);memcpy(p+b,m.i.data(),y);a+=x;b+=y;
            m=Mesh{};
        };
        for(auto& c:world)copy(c.mesh);
        for(auto& c:car)copy(c.mesh);
        if(stats.rt)memcpy(p+b,reflected.data(),reflected.size()*4);
        uint32_t seed=0x2d8193a5;
        auto randomByte=[&](){seed^=seed<<13;seed^=seed>>17;seed^=seed<<5;return uint8_t(seed>>24);};
        // Periodic normal + grain + independent noise used for asphalt and stone.
        p+=vb+ib;
        for(size_t k=0;k<ns;k+=4){p[k+2]=randomByte();p[k+3]=randomByte();}
        auto height=[&](size_t x,size_t y){return int(p[((x%side)+(y%side)*side)*4+2]);};
        for(size_t y=0;y<side;y++)for(size_t x=0;x<side;x++){
            size_t k=(x+y*side)*4;
            p[k]=uint8_t(128+(height(x-1,y)-height(x+1,y))/2);
            p[k+1]=uint8_t(128+(height(x,y-1)-height(x,y+1))/2);
        }
        noise=image(side,side,VK_FORMAT_R8G8B8A8_UNORM,1,10);
        cmd=slots[0].cmd;
        VkCommandBufferBeginInfo begin{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};VK(vkBeginCommandBuffer(cmd,&begin));
        VkBufferCopy v{0,0,vb},i{vb,0,ib};
        vkCmdCopyBuffer(cmd,staging.b,vertices.b,1,&v);vkCmdCopyBuffer(cmd,staging.b,indices.b,1,&i);
        barrier(noise,undefined,dst,0,1,0,1);
        VkBufferImageCopy tex{};tex.bufferOffset=vb+ib;
        tex.imageSubresource={VK_IMAGE_ASPECT_COLOR_BIT,0,0,1};tex.imageExtent={side,side,1};
        vkCmdCopyBufferToImage(cmd,staging.b,noise.image,dst,1,&tex);
        genMips(noise,0,dst);
        if(stats.rt)buildStatic(uint32_t(ni),uint32_t(reflected.size()));
        VK(vkEndCommandBuffer(cmd));
        VkSubmitInfo s{VK_STRUCTURE_TYPE_SUBMIT_INFO};s.commandBufferCount=1;s.pCommandBuffers=&cmd;
        VK(vkQueueSubmit(queue,1,&s,VK_NULL_HANDLE));VK(vkQueueWaitIdle(queue));drop(staging);drop(work);
    }

    VkDescriptorType descriptorType(uint32_t i)const{
        if(i==0)return VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER;
        if(i==7||i==8||(stats.rt&&i>=11))return VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
        if(stats.rt&&i==10)return VK_DESCRIPTOR_TYPE_ACCELERATION_STRUCTURE_KHR;
        return VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    }
    void descriptors(){
        auto sampler=[&](VkSampler& s,bool shadow,bool tile,bool point){
            VkSamplerCreateInfo c{VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO};
            c.magFilter=c.minFilter=point?VK_FILTER_NEAREST:VK_FILTER_LINEAR;
            c.mipmapMode=point?VK_SAMPLER_MIPMAP_MODE_NEAREST:VK_SAMPLER_MIPMAP_MODE_LINEAR;
            c.addressModeU=c.addressModeV=c.addressModeW=tile?VK_SAMPLER_ADDRESS_MODE_REPEAT:VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
            c.maxLod=12;c.anisotropyEnable=tile;c.maxAnisotropy=std::min(8.f,props.limits.maxSamplerAnisotropy);
            c.compareEnable=shadow;c.compareOp=VK_COMPARE_OP_LESS_OR_EQUAL;
            VK(vkCreateSampler(device,&c,nullptr,&s));
        };
        sampler(linear,false,false,false);sampler(comparison,true,false,false);
        sampler(repeat,false,true,false);sampler(nearest,false,false,true);
        VkDescriptorSetLayoutBinding bindings[13]{};
        for(uint32_t i=0;i<13;i++){
            bindings[i]={i,descriptorType(i),1,i>=8?VK_SHADER_STAGE_FRAGMENT_BIT:
                VkShaderStageFlags(VK_SHADER_STAGE_VERTEX_BIT|VK_SHADER_STAGE_FRAGMENT_BIT|VK_SHADER_STAGE_COMPUTE_BIT),nullptr};
        }
        VkDescriptorSetLayoutCreateInfo c{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
        c.bindingCount=13;c.pBindings=bindings;
        VK(vkCreateDescriptorSetLayout(device,&c,nullptr,&setLayout));
        VkPushConstantRange range{VK_SHADER_STAGE_ALL_GRAPHICS,0,sizeof(Pair)};
        VkPipelineLayoutCreateInfo pl{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
        pl.pushConstantRangeCount=1;pl.pPushConstantRanges=&range;pl.setLayoutCount=1;pl.pSetLayouts=&setLayout;
        VK(vkCreatePipelineLayout(device,&pl,nullptr,&layout));
        VkDescriptorPoolSize sizes[]={{bindings[0].descriptorType,2},{bindings[1].descriptorType,20},{bindings[7].descriptorType,8},{VK_DESCRIPTOR_TYPE_ACCELERATION_STRUCTURE_KHR,2}};
        VkDescriptorPoolCreateInfo pc{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
        pc.maxSets=2;pc.poolSizeCount=stats.rt?4:3;pc.pPoolSizes=sizes;
        VK(vkCreateDescriptorPool(device,&pc,nullptr,&descriptorPool));
        for(auto& slot:slots){
            VkDescriptorSetAllocateInfo alloc{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
            alloc.descriptorPool=descriptorPool;alloc.descriptorSetCount=1;alloc.pSetLayouts=&setLayout;
            VK(vkAllocateDescriptorSets(device,&alloc,&slot.set));
        }
    }
    void rebuild(){
        VK(vkDeviceWaitIdle(device));
        VkSurfaceCapabilitiesKHR caps;VK(vkGetPhysicalDeviceSurfaceCapabilitiesKHR(gpu,surface,&caps));
        auto formats=enumerate<VkSurfaceFormatKHR>([&](auto n,auto p){return vkGetPhysicalDeviceSurfaceFormatsKHR(gpu,surface,n,p);});
        auto modes=enumerate<VkPresentModeKHR>([&](auto n,auto p){return vkGetPhysicalDeviceSurfacePresentModesKHR(gpu,surface,n,p);});
        mode=VK_PRESENT_MODE_FIFO_KHR;
        if(bench)for(auto want:{VK_PRESENT_MODE_MAILBOX_KHR,VK_PRESENT_MODE_IMMEDIATE_KHR})
            if(std::find(modes.begin(),modes.end(),want)!=modes.end())mode=want;
        auto sf=formats.at(0);
        for(auto f:formats)if(f.format==VK_FORMAT_B8G8R8A8_UNORM && f.colorSpace==VK_COLOR_SPACE_SRGB_NONLINEAR_KHR)sf=f;
        format=sf.format;srgb=format==VK_FORMAT_B8G8R8A8_SRGB||format==VK_FORMAT_R8G8B8A8_SRGB;
        extent=caps.currentExtent;
        if(!extent.width||!extent.height){dirty=true;return;}
        for(auto& im:backs)drop(im);
        for(auto s:done)vkDestroySemaphore(device,s,nullptr);
        VkSwapchainCreateInfoKHR c{VK_STRUCTURE_TYPE_SWAPCHAIN_CREATE_INFO_KHR};
        c.surface=surface;c.minImageCount=std::max(caps.minImageCount,3u);
        if(caps.maxImageCount)c.minImageCount=std::min(c.minImageCount,caps.maxImageCount);
        c.imageFormat=format;c.imageColorSpace=sf.colorSpace;c.imageExtent=extent;c.imageArrayLayers=1;
        canCapture=(caps.supportedUsageFlags&VK_IMAGE_USAGE_TRANSFER_SRC_BIT)!=0;
        c.imageUsage=VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT|(canCapture?VK_IMAGE_USAGE_TRANSFER_SRC_BIT:0);
        c.preTransform=caps.currentTransform;c.compositeAlpha=VK_COMPOSITE_ALPHA_OPAQUE_BIT_KHR;
        c.presentMode=mode;c.clipped=VK_TRUE;c.oldSwapchain=chain;
        VK(vkCreateSwapchainKHR(device,&c,nullptr,&chain));vkDestroySwapchainKHR(device,c.oldSwapchain,nullptr);
        auto images=enumerate<VkImage>([&](auto n,auto p){return vkGetSwapchainImagesKHR(device,chain,n,p);});
        backs.resize(images.size());done.resize(images.size());
        for(size_t i=0;i<images.size();++i){
            auto& im=backs[i];im.image=images[i];im.w=extent.width;im.h=extent.height;im.view=makeView(im,format);
            VkSemaphoreCreateInfo si{VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO};VK(vkCreateSemaphore(device,&si,nullptr,&done[i]));
        }
        drop(scene);drop(depth);drop(glow);
        scene=image(extent.width,extent.height,hdr);depth=image(scene.w,scene.h,zfmt);
        if(samples!=VK_SAMPLE_COUNT_1_BIT){
            drop(multiScene);drop(multiDepth);
            multiScene=image(scene.w,scene.h,hdr,1,1,samples);
            multiDepth=image(scene.w,scene.h,zfmt,1,1,samples);
        }
        glow=image(std::max(1u,scene.w/4),std::max(1u,scene.h/4),hdr);
        drop(mirror);drop(mirrorZ);drop(guide);
        mirror=image((scene.w+1)/2,(scene.h+1)/2,hdr);mirrorZ=image(mirror.w,mirror.h,zfmt);
        if(stats.rt)guide=image(mirror.w,mirror.h,hdr);
        for(int id=0;id<2;id++){
            auto& slot=slots[id];
            VkDescriptorImageInfo ii[]={{},{comparison,shadows.view,sampled},{linear,stats.rt?mirror.view:cubes[0].view,sampled},
                {repeat,noise.view,sampled},{linear,scene.view,sampled},{nearest,depth.view,sampled},{linear,glow.view,sampled},{},{},
                {linear,stats.rt?guide.view:cubes[1].view,sampled},{linear,cubes[2].view,sampled},{linear,cubes[3].view,sampled},{linear,mirror.view,sampled}};
            VkDescriptorBufferInfo buf[13]{};
            buf[0]={slot.uniform.b,0,sizeof(Uniform)};buf[7]={visibility.b,0,16};buf[8]={water.b,0,water.size};
            buf[11]={vertices.b,0,vertices.size};buf[12]={indices.b,0,indices.size};
            VkWriteDescriptorSetAccelerationStructureKHR acc{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET_ACCELERATION_STRUCTURE_KHR,nullptr,1,&top[id].as.handle};
            VkWriteDescriptorSet w[13]{};
            for(uint32_t k=0;k<13;++k){
                w[k].sType=VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;w[k].descriptorCount=1;w[k].dstSet=slot.set;w[k].dstBinding=k;
                w[k].descriptorType=descriptorType(k);
                if(stats.rt&&k==10)w[k].pNext=&acc;
                else if(w[k].descriptorType!=VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER)w[k].pBufferInfo=&buf[k];else w[k].pImageInfo=&ii[k];
            }
            vkUpdateDescriptorSets(device,13,w,0,nullptr);
        }
        refresh=true;dirty=false;logLine(graphicsInfo(this));
    }
    VkShaderModule shader(const char* name){
        auto file=home/"shaders"/(std::string(name)+".spv");
        std::ifstream in(file,std::ios::binary|std::ios::ate);
        if(!in) throw std::runtime_error(std::string("Missing shader ")+name);
        std::vector<uint32_t> code(size_t(in.tellg())/4);
        in.seekg(0);in.read(reinterpret_cast<char*>(code.data()),code.size()*4);
        VkShaderModuleCreateInfo ci{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
        ci.codeSize=code.size()*4;ci.pCode=code.data();VkShaderModule m;VK(vkCreateShaderModule(device,&ci,nullptr,&m));return m;
    }
    void pipeline(Pipe id,const char* vert,const char* frag){
        VkPipelineShaderStageCreateInfo stages[2]{};
        struct Modules{
            VkDevice d;VkPipelineShaderStageCreateInfo* shaders;
            ~Modules(){for(int i=0;i<2;++i)vkDestroyShaderModule(d,shaders[i].module,nullptr);}
        } modules{device,stages};
        for(int i=0;i<(frag?2:1);++i){
            stages[i].sType=VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
            stages[i].stage=i?VK_SHADER_STAGE_FRAGMENT_BIT:VK_SHADER_STAGE_VERTEX_BIT;
            stages[i].module=shader(i?frag:vert);stages[i].pName="main";
        }
        if(id==Visibility){
            stages[0].stage=VK_SHADER_STAGE_COMPUTE_BIT;
            VkComputePipelineCreateInfo c{VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
            c.layout=layout;c.stage=stages[0];VK(vkCreateComputePipelines(device,{},1,&c,nullptr,&pipelines[id]));
            return;
        }
        bool ui=id==Hud,mesh=id<=EffectsPass,alpha=ui||id==Transparent||id==EffectsPass,z=(mesh&&id!=EffectsPass)||id==Sky||id==ProbeSky;
        VkVertexInputBindingDescription binding{0,ui?uint32_t(sizeof(UiVert)):uint32_t(sizeof(Vertex)),VK_VERTEX_INPUT_RATE_VERTEX};
        VkVertexInputAttributeDescription attrs[]={{0,0,VK_FORMAT_R32G32B32_SFLOAT,0},{1,0,VK_FORMAT_R32G32B32_SFLOAT,12},
            {2,0,VK_FORMAT_R32G32B32_SFLOAT,24},{3,0,VK_FORMAT_R32_UINT,36},{4,0,VK_FORMAT_R32G32_SFLOAT,40}};
        if(ui){attrs[0].format=VK_FORMAT_R32G32_SFLOAT;attrs[1]={1,0,VK_FORMAT_R8G8B8A8_UNORM,8};}
        VkPipelineVertexInputStateCreateInfo vi{VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO};
        vi.pVertexBindingDescriptions=&binding;vi.vertexBindingDescriptionCount=mesh||ui;
        if(id==Shadow){attrs[1]=attrs[3];attrs[2]=attrs[4];}
        vi.pVertexAttributeDescriptions=attrs;vi.vertexAttributeDescriptionCount=ui?2:id==Shadow?3:mesh?5:0;
        VkPipelineInputAssemblyStateCreateInfo ia{VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO};
        ia.topology=VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
        VkPipelineViewportStateCreateInfo vp{VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO};vp.viewportCount=vp.scissorCount=1;
        VkPipelineRasterizationStateCreateInfo rs{VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO};
        rs.lineWidth=1;rs.depthBiasEnable=id==Shadow||id==Transparent;
        rs.depthBiasConstantFactor=id==Shadow?1.5f:-1.f;rs.depthBiasSlopeFactor=id==Shadow?1.75f:-.4f;
        VkPipelineMultisampleStateCreateInfo ms{VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO};ms.rasterizationSamples=VK_SAMPLE_COUNT_1_BIT;
        if(id==Scene||id==Transparent||id==Sky)ms.rasterizationSamples=samples;
        VkPipelineDepthStencilStateCreateInfo ds{VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO};
        ds.depthTestEnable=z;ds.depthWriteEnable=mesh&&!alpha;ds.depthCompareOp=VK_COMPARE_OP_LESS_OR_EQUAL;
        VkPipelineColorBlendAttachmentState blend{alpha,VK_BLEND_FACTOR_SRC_ALPHA,VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA,VK_BLEND_OP_ADD,
            VK_BLEND_FACTOR_ONE,VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA,VK_BLEND_OP_ADD,15};
        VkPipelineColorBlendStateCreateInfo cb{VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO};
        VkPipelineColorBlendAttachmentState blends[]={blend,blend};
        cb.attachmentCount=id==Trace?2:id!=Shadow;cb.pAttachments=blends;
        VkDynamicState dyn[]={VK_DYNAMIC_STATE_VIEWPORT,VK_DYNAMIC_STATE_SCISSOR};
        VkPipelineDynamicStateCreateInfo dy{VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO};dy.dynamicStateCount=2;dy.pDynamicStates=dyn;
        VkPipelineRenderingCreateInfo ri{VK_STRUCTURE_TYPE_PIPELINE_RENDERING_CREATE_INFO};ri.colorAttachmentCount=cb.attachmentCount;
        VkFormat colors[]={hdr,hdr};
        ri.pColorAttachmentFormats=(ui||id==Post)?&format:colors;ri.depthAttachmentFormat=z?zfmt:VK_FORMAT_UNDEFINED;
        VkGraphicsPipelineCreateInfo c{VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO,&ri};
        c.layout=layout;c.stageCount=frag?2:1;c.pStages=stages;c.pVertexInputState=&vi;c.pInputAssemblyState=&ia;
        c.pViewportState=&vp;c.pRasterizationState=&rs;c.pMultisampleState=&ms;c.pDepthStencilState=&ds;c.pColorBlendState=&cb;c.pDynamicState=&dy;
        VK(vkCreateGraphicsPipelines(device,{},1,&c,nullptr,&pipelines[id]));

    }
    void start(){
        init();descriptors();upload();
        if(!(props.limits.framebufferColorSampleCounts&props.limits.framebufferDepthSampleCounts&samples))
            samples=VK_SAMPLE_COUNT_1_BIT;
        shadows=image(shadowSize,shadowSize,zfmt,2);
        if(!stats.rt){
            for(auto& cube:cubes)cube=image(cubeSize,cubeSize,hdr,6,cubeLevels);
            cubeDepth=image(cubeSize,cubeSize,zfmt);
        }
        rebuild();
        auto surfaceShader=stats.rt?"reflect.frag":"world.frag";
        pipeline(Shadow,"shadow.vert","shadow.frag");pipeline(Scene,"world.vert",surfaceShader);
        if(stats.rt)pipeline(Trace,"world.vert","rt.frag");
        else pipeline(Probe,"world.vert","probe.frag");
        pipeline(EffectsPass,"world.vert","effects.frag");
        pipeline(Transparent,"world.vert",surfaceShader);pipeline(Sky,"screen.vert","sky.frag");
        pipeline(ProbeSky,"screen.vert","sky.frag");
        pipeline(Glow,"screen.vert","glow.frag");pipeline(Post,"screen.vert","post.frag");
        pipeline(Hud,"hud.vert","hud.frag");pipeline(Visibility,"sun.comp",nullptr);
    }
    ~Renderer(){
        if(device){
            vkDeviceWaitIdle(device);
            for(auto& s:slots){
                vkDestroyQueryPool(device,s.stamps,nullptr);
                drop(s.uniform);drop(s.dynamicV);drop(s.dynamicI);drop(s.ui);
                vkDestroySemaphore(device,s.ready,nullptr);vkDestroyFence(device,s.fence,nullptr);
            }
            for(auto& im:backs)drop(im);
            for(auto s:done)vkDestroySemaphore(device,s,nullptr);
            for(auto p:pipelines)vkDestroyPipeline(device,p,nullptr);
            for(auto s:{linear,comparison,repeat,nearest})vkDestroySampler(device,s,nullptr);
            for(auto i:{&scene,&depth,&glow,&shadows,&noise,&mirror,&mirrorZ,&guide,&cubeDepth,&multiScene,&multiDepth})drop(*i);
            for(auto& cube:cubes)drop(cube);
            for(auto& t:top){release(t.as);drop(t.scratch);drop(t.transforms);}
            for(auto& a:bottom)release(a);
            drop(staging);drop(work);drop(water);
            drop(vertices);drop(indices);drop(visibility);drop(readback);
            vkDestroyCommandPool(device,pool,nullptr);
            vkDestroySwapchainKHR(device,chain,nullptr);
            vkDestroyDescriptorPool(device,descriptorPool,nullptr);
            vkDestroyPipelineLayout(device,layout,nullptr);
            vkDestroyDescriptorSetLayout(device,setLayout,nullptr);
            vkDestroyDevice(device,nullptr);
        }
        if(surface)vkDestroySurfaceKHR(instance,surface,nullptr);
        if(messenger)reinterpret_cast<PFN_vkDestroyDebugUtilsMessengerEXT>(vkGetInstanceProcAddr(instance,"vkDestroyDebugUtilsMessengerEXT"))(instance,messenger,nullptr);
        if(instance)vkDestroyInstance(instance,nullptr);
    }


    void prepare(Frame& f){
        const auto& c=f.car;
        const auto& cam=f.camera;
        float aspect=getAspect(this);
        auto eye=[&](int k,Vec3 p,Vec3 r,Vec3 y,Vec3 z,float slope,float a){
            u.eye[k]=v4(p,1);u.right[k]=v4(r*(slope*a));u.up[k]=v4(y*slope);u.front[k]=v4(z);
            u.vp[k]=perspective(slope,a)*view(p,r,y,z);
        };
        eye(0,cam.p,cam.r,cam.u,cam.f,cam.slope,aspect);
        const Vec3 sun=normalize(Vec3{.77f,.338f,.47f});
        u.light=v4(sun,f.time);u.params={float(c.braking),float(c.gear<0),f.shade,f.dt};
        u.car=v4(c.p,float(shadowSize));u.screen={1.f/scene.w,1.f/scene.h,aspect,float(srgb)};
        u.sun=u.vp[0]*v4(sun);
        Vec3 sx=normalize(cross({0,1,0},-sun)),sy=cross(-sun,sx);
        for(int k=1;k<=2;++k){
            float radius=k==1?23.f:132.f,step=2*radius/shadowSize;
            Vec3 center=c.p+cam.f*radius*.48f;
            auto snap=[&](Vec3 axis){float d=dot(axis,center);return axis*(roundf(d/step)*step-d);};
            center+=snap(sx)+snap(sy);
            Matrix ortho={{{1/radius,0,0,0},{0,-1/radius,0,0},{0,0,1/500.f,0},{0,0,.5f,1}}};
            u.vp[k]=ortho*view(center,sx,sy,-sun);
            u.eye[k]=v4(center);
        }
        // Vulkan cubemap address axes: increasing v goes down.
        Vec3 dirs[]={{1,0,0},{-1,0,0},{0,1,0},{0,-1,0},{0,0,1},{0,0,-1}};
        u.objects[0]=model();
        u.control={float(f.count),0,0,float(refresh||f.refresh)};
        for(int id=0;id<f.count;++id){
            const auto& car=f.at(id);
            Vec3 origin=car.p+car.up()*.62f;
            for(int i=0;i<6;++i){
                Vec3 y=i==2?dirs[5]:i==3?dirs[4]:dirs[2];
                eye(3+id*6+i,origin,cross(y,dirs[i]),y,dirs[i],1,1);
            }
            int base=1+9*id;
            u.objects[base]=model(car.p-car.up()*tune::ride,car.q);
            u.tread[id]={car.wheels[0].wetness,car.wheels[1].wetness,car.wheels[2].wetness,car.wheels[3].wetness};
            float wet=0;
            auto& shape=car.body();
            for(int i=0;i<4;i++){
                const Wheel& w=car.wheels[i];wet+=w.wetness;
                Vec3 pos=car.p+car.right()*(i%2?shape.halfTrack:-shape.halfTrack)+car.forward()*(i<2?shape.halfBase:-shape.halfBase)
                         +car.up()*(tune::radius-tune::ride+w.travel);
                Quat turn=car.q*axisAngle({0,1,0},w.steer);
                Quat side=axisAngle({0,1,0},i%2?0.f:pi);
                u.objects[base+1+i]=model(pos,turn*axisAngle({1,0,0},w.spin)*side);
                u.objects[base+5+i]=model(pos,turn*side);
            }
            u.vehicle[id]={float(car.braking),float(car.gear<0),wet*.25f,shape.halfLength};
        }
        if(stats.rt)u.vp[27]=u.vp[0];
        // Nearby pools share a tangent plane only while height and normal agree.
        if(!stats.rt){
            float arc=track.query(cam.p).road.s,best=1e6f;
            for(int j=-48;j<=48;j+=2){
                Road road=track.at(arc+j);
                if(!Track::wetSection(road.s))continue;
                for(int x=-5;x<=5;++x){
                    auto p=Track::point(road,float(x));
                    Vec3 diff=p-cam.p;float d=length(diff);
                    if(dot(cam.f,diff)<d*.42f)continue;
                    float score=fabsf(d-10)+fabsf(float(x))*.09f;
                    if(score>=best||Track::waterDepth(road,float(x))<.38f)continue;
                    auto hit=track.query(p);
                    Vec3 n=hit.n;if(n.y<.989f)continue;
                    auto flip=[&](Vec3 v){return v-n*(2*dot(n,v));};
                    u.plane=v4(n,-dot(n,p));best=score;u.control.y=1;
                    eye(27,p+flip(cam.p-p),flip(cam.r),flip(cam.u),flip(cam.f),cam.slope,aspect);
                }
            }
        }
    }
    void beginPass(Image* target,Image* z,int slice=-1){
        VkRenderingAttachmentInfo col{VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO},dep=col;
        col.loadOp=VK_ATTACHMENT_LOAD_OP_DONT_CARE;col.storeOp=VK_ATTACHMENT_STORE_OP_STORE;
        if(target) {
            col.imageView=slice<0?target->view:target->slice[slice];col.imageLayout=colorTarget;
        }
        if(z){
            dep.imageView=z==&shadows?z->slice[slice]:z->view;dep.imageLayout=depthTarget;
            dep.loadOp=VK_ATTACHMENT_LOAD_OP_CLEAR;dep.storeOp=VK_ATTACHMENT_STORE_OP_STORE;dep.clearValue.depthStencil.depth=1;
        }
        if(target==&scene&&!z)col.loadOp=VK_ATTACHMENT_LOAD_OP_LOAD;
        if(target==&scene && z && samples!=VK_SAMPLE_COUNT_1_BIT){
            barrier(multiScene,undefined,colorTarget);barrier(multiDepth,undefined,depthTarget);
            col.resolveMode=VK_RESOLVE_MODE_AVERAGE_BIT;col.resolveImageView=scene.view;col.resolveImageLayout=colorTarget;
            dep.resolveMode=VK_RESOLVE_MODE_SAMPLE_ZERO_BIT;dep.resolveImageView=depth.view;dep.resolveImageLayout=depthTarget;
            col.imageView=multiScene.view;dep.imageView=multiDepth.view;
            col.storeOp=dep.storeOp=VK_ATTACHMENT_STORE_OP_DONT_CARE;
        }
        auto& im=target?*target:*z;
        VkRenderingInfo ri{VK_STRUCTURE_TYPE_RENDERING_INFO};ri.renderArea.extent={im.w,im.h};ri.layerCount=1;
        VkRenderingAttachmentInfo colors[]={col,col};
        if(target==&mirror&&stats.rt){
            colors[0].loadOp=colors[1].loadOp=VK_ATTACHMENT_LOAD_OP_CLEAR;colors[1].imageView=guide.view;
        }
        ri.colorAttachmentCount=target==&mirror&&stats.rt?2:target?1:0;ri.pColorAttachments=colors;ri.pDepthAttachment=z?&dep:nullptr;
        vkCmdBeginRendering(cmd,&ri);
        VkViewport vp{0,0,float(im.w),float(im.h),0,1};
        vkCmdSetViewport(cmd,0,1,&vp);vkCmdSetScissor(cmd,0,1,&ri.renderArea);
    }
    void bind(Pipe p){vkCmdBindPipeline(cmd,VK_PIPELINE_BIND_POINT_GRAPHICS,pipelines[p]);}
    void push(int k,int obj){
        Pair pair{k,obj};vkCmdPushConstants(cmd,layout,VK_SHADER_STAGE_ALL_GRAPHICS,0,sizeof(pair),&pair);
    }
    void geometry(const Buffer& vb,const Buffer& ib){
        VkDeviceSize off=0;vkCmdBindVertexBuffers(cmd,0,1,&vb.b,&off);
        vkCmdBindIndexBuffer(cmd,ib.b,0,VK_INDEX_TYPE_UINT32);
    }
    void environment(int k,const Frame& f){
        bool shadow=k==1||k==2,trace=k==27&&stats.rt;
        bind(shadow?Shadow:k==0?Scene:trace?Trace:Probe);
        geometry(vertices,indices);
        push(k,0);
        auto render=[&](const Batch& b,uint32_t n=1){vkCmdDrawIndexed(cmd,b.count,n,b.first,0,0);};
        // Six normalized clip planes for sphere culling, including Vulkan's near z=0.
        const auto& m=u.vp[k].c;
        Vec4 planes[6];
        for(int i=0;i<6;i++){
            auto eq=[i](Vec4 v){return i==0?v.w+v.x:i==1?v.w-v.x:i==2?v.w+v.y:i==3?v.w-v.y:i==4?v.z:v.w-v.z;};
            Vec3 n{eq(m[0]),eq(m[1]),eq(m[2])};float s=1/length(n);planes[i]=v4(n*s,eq(m[3])*s);
        }
        for(const auto& b:batches){
            if(shadow&&!b.shadow) continue;
            float d=std::max(0.f,length(f.camera.p-b.center)-b.radius);
            if(d<b.nearD||d>=b.farD)continue;
            bool in=true;
            for(auto q:planes)if(q.x*b.center.x+q.y*b.center.y+q.z*b.center.z+q.w < -b.radius){in=false;break;}
            if(in) render(b);
        }
        for(int i=0;i<f.count;++i){
            if(k>=3&&k<27&&(k-3)/6==i)continue;
            bool in=true;
            auto p=f.at(i).p;
            for(auto q:planes)if(q.x*p.x+q.y*p.y+q.z*p.z+q.w < -3){in=false;break;}
            if(!in)continue;
            push(k,1+i*9);render(body[i]);
            if(k>=3)render(glass[i]);
            push(k,2+i*9);render(wheel[i],4);
            push(k,6+i*9);render(caliper[i],4);
        }
        if(!shadow&&!trace){push(k,0);bind(k?ProbeSky:Sky);vkCmdDraw(cmd,3,1,0,0);}
        if(!k){
            bind(Transparent);
            for(int i=f.count-1;i>=0;i--){push(k,1+9*i);render(glass[i]);}
        }
        vkCmdEndRendering(cmd);
    }
    void reflections(Frame& f){
        if(!stats.rt){
            int priority=-1;float best=1e9f;
            for(int i=1;i<f.count;i++){
                Vec3 diff=f.at(i).p-f.camera.p;float d=length(diff);
                if(d>105||dot(diff,f.camera.f)<-3)continue;
                float key=d*(1+((frame+i)%3)*2.5f);
                if(key<best){best=key;priority=i;}
            }
            for(int id=0;id<4;id++){
                auto& cube=cubes[id];
                if(id>=f.count){if(refresh)barrier(cube,undefined,sampled);continue;}
                uint32_t count=refresh||f.refresh?6:id==0?faces:id==priority?2:((frame+id)%6==0?1:0);
                for(uint32_t i=0;i<count;++i){
                    uint32_t k=face[id];face[id]=(k+1)%6;
                    barrier(cube,undefined,colorTarget,k,1,0,1);
                    barrier(cubeDepth,undefined,depthTarget);
                    beginPass(&cube,&cubeDepth,int(k));environment(3+id*6+k,f);
                    genMips(cube,k,colorTarget);
                }
            }
            if(u.control.y==0){barrier(mirror,undefined,sampled);return;}
        }else barrier(guide,undefined,colorTarget);
        barrier(mirror,undefined,colorTarget);barrier(mirrorZ,undefined,depthTarget);
        beginPass(&mirror,&mirrorZ);environment(27,f);
        barrier(mirror,colorTarget,sampled);
        if(stats.rt)barrier(guide,colorTarget,sampled);
    }
    void timing(Slot& s){
        if(!s.timed)return;
        uint64_t ticks[4]{};
        VK(vkGetQueryPoolResults(device,s.stamps,0,4,sizeof(ticks),ticks,8,VK_QUERY_RESULT_64_BIT|VK_QUERY_RESULT_WAIT_BIT));
        auto ms=[&](int i){return float((ticks[i+1]-ticks[i])&(UINT64_MAX>>(64-stampBits)))*props.limits.timestampPeriod*.000001f;};
        stats.buildMs=stats.rt?ms(0):0;stats.reflectionMs=ms(2);
    }
    void record(Slot& s,Image& back,Frame& f,bool capture){
        auto fill=[&](Buffer& b,const auto& data,VkBufferUsageFlags usage){
            size_t bytes=data.size()*sizeof(data[0]);if(bytes==0)return;
            if(bytes>b.size){drop(b);b=buffer(bytes*2+65536,usage);}
            memcpy(b.map,data.data(),bytes);
        };
        prepare(f);
        memcpy(s.uniform.map,&u,sizeof(u));
        fill(s.dynamicV,f.fx.v,VK_BUFFER_USAGE_VERTEX_BUFFER_BIT);
        fill(s.dynamicI,f.fx.i,VK_BUFFER_USAGE_INDEX_BUFFER_BIT);fill(s.ui,f.hud,VK_BUFFER_USAGE_VERTEX_BUFFER_BIT);
        cmd=s.cmd;
        VK(vkResetCommandBuffer(cmd,0));VkCommandBufferBeginInfo begin{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
        begin.flags=VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;VK(vkBeginCommandBuffer(cmd,&begin));
        vkCmdBindDescriptorSets(cmd,VK_PIPELINE_BIND_POINT_GRAPHICS,layout,0,1,&s.set,0,nullptr);
        auto stamp=[&](uint32_t i){if(s.stamps)vkCmdWriteTimestamp(cmd,VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT,s.stamps,i);};
        if(s.stamps){vkCmdResetQueryPool(cmd,s.stamps,0,4);s.timed=true;}
        stamp(0);
        if(stats.rt)updateInstances(f.count);
        stamp(1);
        barrier(shadows,undefined,depthTarget);
        for(int k=1;k<=2;++k){beginPass(nullptr,&shadows,k-1);environment(k,f);}
        barrier(shadows,depthTarget,sampled);
        stamp(2);reflections(f);stamp(3);
        refresh=f.refresh=false;
        barrier(scene,undefined,colorTarget);barrier(depth,undefined,depthTarget);
        beginPass(&scene,&depth);environment(0,f);
        barrier(depth,depthTarget,sampled);
        if(!f.fx.i.empty()){
            barrier(scene,colorTarget,colorTarget);beginPass(&scene,nullptr);
            geometry(s.dynamicV,s.dynamicI);bind(EffectsPass);push(0,0);
            vkCmdDrawIndexed(cmd,uint32_t(f.fx.i.size()),1,0,0,0);vkCmdEndRendering(cmd);
        }
        barrier(scene,colorTarget,sampled);
        vkCmdBindDescriptorSets(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,layout,0,1,&s.set,0,nullptr);
        vkCmdBindPipeline(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,pipelines[Visibility]);
        VkMemoryBarrier mem{VK_STRUCTURE_TYPE_MEMORY_BARRIER};
        mem.srcAccessMask=VK_ACCESS_SHADER_WRITE_BIT;mem.dstAccessMask=VK_ACCESS_SHADER_READ_BIT|VK_ACCESS_SHADER_WRITE_BIT;
        vkCmdPipelineBarrier(cmd,VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,0,1,&mem,0,nullptr,0,nullptr);
        vkCmdDispatch(cmd,1,1,1);
        vkCmdPipelineBarrier(cmd,VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT,0,1,&mem,0,nullptr,0,nullptr);
        barrier(glow,undefined,colorTarget);beginPass(&glow,nullptr);
        bind(Glow);vkCmdDraw(cmd,3,1,0,0);vkCmdEndRendering(cmd);barrier(glow,colorTarget,sampled);
        barrier(back,undefined,colorTarget);beginPass(&back,nullptr);
        bind(Post);vkCmdDraw(cmd,3,1,0,0);
        if(!f.hud.empty()){
            VkDeviceSize off=0;bind(Hud);vkCmdBindVertexBuffers(cmd,0,1,&s.ui.b,&off);
            vkCmdDraw(cmd,uint32_t(f.hud.size()),1,0,0);
        }
        vkCmdEndRendering(cmd);
        if(capture){
            barrier(back,colorTarget,src);
            VkDeviceSize bytes=back.w*back.h*4ull;
            if(readback.size<bytes){drop(readback);readback=buffer(bytes,VK_BUFFER_USAGE_TRANSFER_DST_BIT);}
            VkBufferImageCopy copy{};copy.imageSubresource={VK_IMAGE_ASPECT_COLOR_BIT,0,0,1};copy.imageExtent={back.w,back.h,1};
            vkCmdCopyImageToBuffer(cmd,back.image,src,readback.b,1,&copy);
        }
        barrier(back,capture?src:colorTarget,VK_IMAGE_LAYOUT_PRESENT_SRC_KHR);
        VK(vkEndCommandBuffer(cmd));
    }
    void save(const wchar_t* name){
        BITMAPFILEHEADER file{};BITMAPINFOHEADER h{};
        file.bfType=0x4d42;file.bfOffBits=sizeof(file)+sizeof(h);file.bfSize=file.bfOffBits+scene.w*scene.h*4;
        h.biSize=sizeof(h);h.biWidth=scene.w;h.biHeight=-LONG(scene.h);h.biPlanes=1;h.biBitCount=32;
        std::ofstream out(home/name,std::ios::binary);
        out.write(reinterpret_cast<char*>(&file),sizeof(file));out.write(reinterpret_cast<char*>(&h),sizeof(h));
        out.write(static_cast<char*>(readback.map),scene.w*scene.h*4);
    }
};
Renderer* createRenderer(void* window,bool benchmark,int shadowSize,int faces,bool msaa,Rt request,bool simulate){
    std::string warning;
    for(;;){
        auto r=std::make_unique<Renderer>();r->window=static_cast<HWND>(window);r->bench=benchmark;
        r->shadowSize=shadowSize;r->faces=faces;r->samples=msaa?VK_SAMPLE_COUNT_4_BIT:VK_SAMPLE_COUNT_1_BIT;
        r->stats.request=request;r->stats.warning=warning;r->stats.rt=request!=Rt::Off&&warning.empty();r->simulate=simulate;
        try{r->start();return r.release();}
        catch(const std::exception& e){
            if(!r->stats.rt)throw;
            warning=e.what();logLine("RT unavailable, switching to raster: "+warning);
            if(warning.size()>40||warning.find_first_not_of("ABCDEFGHIJKLMNOPQRSTUVWXYZ /0123456789")!=std::string::npos)
                warning="RT SETUP FAILED / SEE ASTRA.LOG";
        }
    }
}
Graphics status(Renderer* r){
    r->stats.deviceMiB=double(r->allocated)/1048576.;return r->stats;
}
void destroyRenderer(Renderer* r){delete r;}
float getAspect(Renderer* r){return float(r->extent.width)/std::max(1u,r->extent.height);}
std::string graphicsInfo(Renderer* r){
    std::ostringstream s;s<<r->props.deviceName<<" | "<<r->extent.width<<"x"<<r->extent.height<<" | "
        <<(r->mode==VK_PRESENT_MODE_IMMEDIATE_KHR?"IMMEDIATE":r->mode==VK_PRESENT_MODE_MAILBOX_KHR?"MAILBOX":"FIFO")
        <<" | shadows "<<r->shadowSize<<" | faces "<<r->faces<<" | samples "<<r->samples
        <<" | requested "<<modeName(r->stats.request)<<" active "<<(r->stats.rt?"RT":"RASTER")
        <<" | reflection "<<r->mirror.w<<"x"<<r->mirror.h<<" | Vulkan driver "<<r->props.driverVersion
        <<" | allocation MiB "<<status(r).deviceMiB;return s.str();
}
bool draw(Renderer* r,Frame& f,bool resize,const wchar_t* capture){
    if(resize||r->dirty){r->rebuild();if(r->dirty)return false;}
    auto& s=r->slots[r->frame%2];
    auto wait=[&](){VK(vkWaitForFences(r->device,1,&s.fence,VK_TRUE,UINT64_MAX));};
    wait();r->timing(s);uint32_t i;
    VkResult ac=vkAcquireNextImageKHR(r->device,r->chain,UINT64_MAX,s.ready,{},&i);
    if(ac==VK_ERROR_OUT_OF_DATE_KHR){r->dirty=true;return false;}
    if(ac==VK_SUBOPTIMAL_KHR)r->dirty=true;else VK(ac);
    r->record(s,r->backs[i],f,capture&&r->canCapture);
    VK(vkResetFences(r->device,1,&s.fence));
    VkPipelineStageFlags stage=VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
    VkSubmitInfo sub{VK_STRUCTURE_TYPE_SUBMIT_INFO};sub.waitSemaphoreCount=sub.signalSemaphoreCount=sub.commandBufferCount=1;
    sub.pWaitSemaphores=&s.ready;sub.pWaitDstStageMask=&stage;sub.pCommandBuffers=&s.cmd;sub.pSignalSemaphores=&r->done[i];
    VK(vkQueueSubmit(r->queue,1,&sub,s.fence));
    VkPresentInfoKHR p{VK_STRUCTURE_TYPE_PRESENT_INFO_KHR};p.waitSemaphoreCount=p.swapchainCount=1;
    p.pWaitSemaphores=&r->done[i];p.pSwapchains=&r->chain;p.pImageIndices=&i;
    auto res=vkQueuePresentKHR(r->queue,&p);
    if(res==VK_ERROR_OUT_OF_DATE_KHR||res==VK_SUBOPTIMAL_KHR)r->dirty=true;else VK(res);
    if(capture&&r->canCapture){wait();r->timing(s);r->save(capture);}
    ++r->frame;return true;
}
}
