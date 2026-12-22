// Included inside Renderer. Optional Vulkan resources never enter a forced raster device.
    struct Structure {
        Buffer buffer;
        VkAccelerationStructureKHR handle{};
        VkDeviceAddress address{};
        uint32_t first=0;
    };
    struct Top {
        Structure as;
        Buffer transforms,scratch;
        uint32_t count=0;
    } top[2];
    Structure bottom[13]; // world, then body/glazing, shared wheel and caliper per model
    VkPhysicalDeviceAccelerationStructurePropertiesKHR limits{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_ACCELERATION_STRUCTURE_PROPERTIES_KHR};
    PFN_vkCreateAccelerationStructureKHR createAS{};
    PFN_vkDestroyAccelerationStructureKHR destroyAS{};
    PFN_vkGetAccelerationStructureBuildSizesKHR getSizes{};
    PFN_vkGetAccelerationStructureDeviceAddressKHR asAddress{};
    PFN_vkCmdBuildAccelerationStructuresKHR buildAS{};
    Graphics stats;
    bool simulate=false;
    uint32_t stampBits=0;
    VkDeviceSize allocated=0;
    Buffer staging,work;
    void configure(VkDeviceCreateInfo& d,VkPhysicalDeviceVulkan13Features& f){
        const char* ext[]={"VK_KHR_swapchain","VK_KHR_acceleration_structure","VK_KHR_ray_query","VK_KHR_deferred_host_operations"};
        d.enabledExtensionCount=1;d.ppEnabledExtensionNames=ext;
        if(!stats.rt){VK(vkCreateDevice(gpu,&d,nullptr,&device));return;}
        require(!simulate,"SIMULATED MISSING RAY QUERY");
        auto list=enumerate<VkExtensionProperties>([&](auto n,auto p){return vkEnumerateDeviceExtensionProperties(gpu,nullptr,n,p);});
        auto has=[&](const char* name){return std::any_of(list.begin(),list.end(),[&](auto& e){return !strcmp(name,e.extensionName);});};
        require(has(ext[1])&&has(ext[2])&&has(ext[3]),"DEVICE LACKS RAY QUERY EXTENSIONS");
        // Vulkan 1.3 includes SPIR-V 1.4, descriptor indexing, BDA and shader float controls.
        VkPhysicalDeviceRayQueryFeaturesKHR ray{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_RAY_QUERY_FEATURES_KHR};
        VkPhysicalDeviceAccelerationStructureFeaturesKHR accel{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_ACCELERATION_STRUCTURE_FEATURES_KHR,&ray};
        VkPhysicalDeviceBufferDeviceAddressFeatures addr{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_BUFFER_DEVICE_ADDRESS_FEATURES,&accel};
        VkPhysicalDeviceFeatures2 features{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2,&addr};
        vkGetPhysicalDeviceFeatures2(gpu,&features);
        require(addr.bufferDeviceAddress&&accel.accelerationStructure&&ray.rayQuery,"MISSING RAY QUERY OR ADDRESS FEATURE");
        VkPhysicalDeviceProperties2 p{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2,&limits};vkGetPhysicalDeviceProperties2(gpu,&p);
        VkFormatProperties formatProps{};vkGetPhysicalDeviceFormatProperties(gpu,VK_FORMAT_R32G32B32_SFLOAT,&formatProps);
        require(limits.maxInstanceCount>=37 && limits.maxGeometryCount>=1 && limits.maxPerStageDescriptorAccelerationStructures>=1 &&
                limits.maxDescriptorSetAccelerationStructures>=1 && limits.minAccelerationStructureScratchOffsetAlignment &&
                (formatProps.bufferFeatures&VK_FORMAT_FEATURE_ACCELERATION_STRUCTURE_VERTEX_BUFFER_BIT_KHR),"INSUFFICIENT ACCELERATION LIMITS");
        VkPhysicalDeviceMemoryBudgetPropertiesEXT budget{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_MEMORY_BUDGET_PROPERTIES_EXT};
        bool haveBudget=has("VK_EXT_memory_budget");
        VkPhysicalDeviceMemoryProperties2 mp{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_MEMORY_PROPERTIES_2,haveBudget?&budget:nullptr};
        vkGetPhysicalDeviceMemoryProperties2(gpu,&mp);
        VkDeviceSize room=0;
        for(uint32_t i=0;i<mp.memoryProperties.memoryHeapCount;i++){
            auto heap=mp.memoryProperties.memoryHeaps[i];
            if(heap.flags&VK_MEMORY_HEAP_DEVICE_LOCAL_BIT)
                room=std::max(room,haveBudget?budget.heapBudget[i]-std::min(budget.heapBudget[i],budget.heapUsage[i]):heap.size/2);
        }
        logLine("RT memory headroom MiB "+std::to_string(room>>20)+(haveBudget?" (heap budget)":" (half heap estimate)"));
        require(room>768ull*1024*1024,"LOW DEVICE MEMORY BUDGET");
        require(fs::exists(home/"shaders/rt.frag.spv") && fs::exists(home/"shaders/reflect.frag.spv"),"RT SHADERS MISSING");
        accel={VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_ACCELERATION_STRUCTURE_FEATURES_KHR,&ray,VK_TRUE};
        addr={VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_BUFFER_DEVICE_ADDRESS_FEATURES,&accel,VK_TRUE};
        f.pNext=&addr;d.enabledExtensionCount=4;
        VK(vkCreateDevice(gpu,&d,nullptr,&device));
#define LOAD_AS(v,name) v=reinterpret_cast<PFN_##name>(vkGetDeviceProcAddr(device,#name));require(v!=nullptr,"MISSING DEVICE PROCEDURE")
        LOAD_AS(createAS,vkCreateAccelerationStructureKHR);
        LOAD_AS(destroyAS,vkDestroyAccelerationStructureKHR);
        LOAD_AS(asAddress,vkGetAccelerationStructureDeviceAddressKHR);
        LOAD_AS(getSizes,vkGetAccelerationStructureBuildSizesKHR);
        LOAD_AS(buildAS,vkCmdBuildAccelerationStructuresKHR);
#undef LOAD_AS
        require(vkGetDeviceProcAddr(device,"vkGetBufferDeviceAddress")!=nullptr,"MISSING ADDRESS PROCEDURE");
    }
    VkDeviceAddress address(const Buffer& b){
        VkBufferDeviceAddressInfo i{VK_STRUCTURE_TYPE_BUFFER_DEVICE_ADDRESS_INFO,nullptr,b.b};
        return vkGetBufferDeviceAddress(device,&i);
    }
    void release(Structure& a){
        if(a.handle)destroyAS(device,a.handle,nullptr);
        drop(a.buffer);
    }
    using Build=VkAccelerationStructureBuildGeometryInfoKHR;
    using Geometry=VkAccelerationStructureGeometryKHR;
    VkDeviceSize allocateAS(Structure& a,Build& build,uint32_t count){
        require(count<=limits.maxPrimitiveCount,"SCENE EXCEEDS RT PRIMITIVE LIMIT");
        VkAccelerationStructureBuildSizesInfoKHR size{VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_SIZES_INFO_KHR};
        getSizes(device,VK_ACCELERATION_STRUCTURE_BUILD_TYPE_DEVICE_KHR,&build,&count,&size);
        a.buffer=buffer(size.accelerationStructureSize,VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_STORAGE_BIT_KHR|VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT,false);
        VkAccelerationStructureCreateInfoKHR c{VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_CREATE_INFO_KHR};
        c.buffer=a.buffer.b;c.size=size.accelerationStructureSize;c.type=build.type;
        VK(createAS(device,&c,nullptr,&a.handle));
        build.dstAccelerationStructure=a.handle;
        VkAccelerationStructureDeviceAddressInfoKHR query{VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_DEVICE_ADDRESS_INFO_KHR,nullptr,a.handle};
        a.address=asAddress(device,&query);
        return std::max(size.buildScratchSize,size.updateScratchSize)+limits.minAccelerationStructureScratchOffsetAlignment;
    }
    Buffer scratchBuffer(VkDeviceSize bytes){return buffer(bytes,VK_BUFFER_USAGE_STORAGE_BUFFER_BIT|VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT,false);}
    void buildStructure(Build& build,Buffer& scratch,uint32_t count,bool tlas){
        VkDeviceAddress mask=limits.minAccelerationStructureScratchOffsetAlignment-1;
        build.scratchData.deviceAddress=(address(scratch)+mask)&~mask;
        VkAccelerationStructureBuildRangeInfoKHR range{count};
        const auto* ranges=&range;buildAS(cmd,1,&build,&ranges);
        VkMemoryBarrier m{VK_STRUCTURE_TYPE_MEMORY_BARRIER};
        m.srcAccessMask=VK_ACCESS_ACCELERATION_STRUCTURE_WRITE_BIT_KHR;
        m.dstAccessMask=VK_ACCESS_ACCELERATION_STRUCTURE_READ_BIT_KHR;
        if(!tlas)m.dstAccessMask|=VK_ACCESS_ACCELERATION_STRUCTURE_WRITE_BIT_KHR;
        vkCmdPipelineBarrier(cmd,VK_PIPELINE_STAGE_ACCELERATION_STRUCTURE_BUILD_BIT_KHR,
            tlas?VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT:VK_PIPELINE_STAGE_ACCELERATION_STRUCTURE_BUILD_BIT_KHR,0,1,&m,0,nullptr,0,nullptr);
    }
    Build topDescription(Geometry& g,Top& t){
        g.geometryType=VK_GEOMETRY_TYPE_INSTANCES_KHR;
        g.geometry.instances={VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_INSTANCES_DATA_KHR};
        g.geometry.instances.data.deviceAddress=address(t.transforms);
        Build b{VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_GEOMETRY_INFO_KHR};
        b.type=VK_ACCELERATION_STRUCTURE_TYPE_TOP_LEVEL_KHR;
        b.flags=VK_BUILD_ACCELERATION_STRUCTURE_ALLOW_UPDATE_BIT_KHR|VK_BUILD_ACCELERATION_STRUCTURE_PREFER_FAST_TRACE_BIT_KHR;
        b.geometryCount=1;b.pGeometries=&g;b.dstAccelerationStructure=t.as.handle;return b;
    }
    void buildStatic(uint32_t firstWorld,uint32_t worldCount){
        Geometry geom[13]{};Build builds[13]{};uint32_t counts[13]{};
        VkDeviceSize largest=0;
        for(int i=0;i<13;i++){
            int id=(i-1)/3;
            Batch b=i==0?Batch{firstWorld,worldCount}:i%3==1?body[id]:i%3==2?wheel[id]:caliper[id];
            if(i%3==1)b.count+=glass[id].count;
            auto& g=geom[i];g.sType=VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_KHR;
            g.geometryType=VK_GEOMETRY_TYPE_TRIANGLES_KHR;g.flags=VK_GEOMETRY_OPAQUE_BIT_KHR;
            auto& tri=g.geometry.triangles;
            tri.sType=VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_TRIANGLES_DATA_KHR;
            tri.vertexFormat=VK_FORMAT_R32G32B32_SFLOAT;tri.vertexData.deviceAddress=address(vertices);tri.vertexStride=sizeof(Vertex);
            tri.maxVertex=uint32_t(vertices.size/sizeof(Vertex))-1;
            tri.indexType=VK_INDEX_TYPE_UINT32;tri.indexData.deviceAddress=address(indices)+4ull*b.first;
            auto& build=builds[i];build.sType=VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_GEOMETRY_INFO_KHR;
            build.type=VK_ACCELERATION_STRUCTURE_TYPE_BOTTOM_LEVEL_KHR;
            build.flags=VK_BUILD_ACCELERATION_STRUCTURE_PREFER_FAST_TRACE_BIT_KHR;
            build.geometryCount=1;build.pGeometries=&g;
            counts[i]=b.count/3;bottom[i].first=b.first/3;
            largest=std::max(largest,allocateAS(bottom[i],build,counts[i]));
        }
        work=scratchBuffer(largest);
        VkMemoryBarrier mem{VK_STRUCTURE_TYPE_MEMORY_BARRIER};
        mem.srcAccessMask=VK_ACCESS_TRANSFER_WRITE_BIT;mem.dstAccessMask=VK_ACCESS_MEMORY_READ_BIT;
        vkCmdPipelineBarrier(cmd,VK_PIPELINE_STAGE_TRANSFER_BIT,VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,0,1,&mem,0,nullptr,0,nullptr);
        for(int i=0;i<13;i++)buildStructure(builds[i],work,counts[i],false);
        for(auto& t:top){
            t.transforms=buffer(37*sizeof(VkAccelerationStructureInstanceKHR),VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_BUILD_INPUT_READ_ONLY_BIT_KHR|VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT);
            Geometry g{VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_KHR};
            auto b=topDescription(g,t);t.scratch=scratchBuffer(allocateAS(t.as,b,37));
        }
    }
    void updateInstances(int cars){
        Top& t=top[frame%2];
        uint32_t count=1+9*cars;
        for(uint32_t i=0;i<count;i++){
            int part=int(i-1)%9;
            auto& a=bottom[i?1+(i-1)/9*3+(part==0?0:part<=4?1:2):0];
            VkAccelerationStructureInstanceKHR x{};
            auto& m=u.objects[i].c;
            for(int j=0;j<4;j++){x.transform.matrix[0][j]=m[j].x;x.transform.matrix[1][j]=m[j].y;x.transform.matrix[2][j]=m[j].z;}
            x.instanceCustomIndex=a.first;x.mask=0xff;x.flags=VK_GEOMETRY_INSTANCE_TRIANGLE_FACING_CULL_DISABLE_BIT_KHR;
            x.accelerationStructureReference=a.address;
            static_cast<VkAccelerationStructureInstanceKHR*>(t.transforms.map)[i]=x;
        }
        Geometry g{VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_KHR};
        auto b=topDescription(g,t);
        if(t.count==count){b.srcAccelerationStructure=t.as.handle;b.mode=VK_BUILD_ACCELERATION_STRUCTURE_MODE_UPDATE_KHR;}
        buildStructure(b,t.scratch,count,true);stats.instances=t.count=count;
    }
