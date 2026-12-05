#include "app.h"
#include "materials.h"
#include "rapidjson/document.h"
#include "rapidjson/writer.h"
#include "rapidjson/stringbuffer.h"
#include "rapidjson/filereadstream.h"

Material material_data[256];
float material_colours[256 * 3];

#include <iostream>
#include <math.h>
int load_materials() {
    // Read the entire file into a string
    std::string materials_location = find_shader_file("../cpp/materials.json");
    std::string rules_location = find_shader_file("../cpp/rules.json");

    FILE* materials_file = fopen(materials_location.c_str(), "r");

    if (materials_file == nullptr) {
        std::cerr << "Failed to locate materials.json!";
        return -1;
    }

    // Use a FileReadStream to read the data from the file
    char readBuffer[65536];
    rapidjson::FileReadStream materials_json(materials_file, readBuffer,
                                 sizeof(readBuffer));

    // Parse the JSON data using a Document object
    rapidjson::Document materials_document;
    materials_document.ParseStream(materials_json);

    fclose(materials_file);

    FILE* rules_file = fopen(rules_location.c_str(), "r");

    if (rules_file == nullptr) {
        std::cerr << "Failed to locate rules.json!";
        return -1;
    }

    char readBuffer2[65536];
    rapidjson::FileReadStream rules_json(rules_file, readBuffer2,
                                 sizeof(readBuffer2));

    // Parse the JSON data using a Document object
    rapidjson::Document rules_document;
    rules_document.ParseStream(rules_json);

    // Close the files
    fclose(rules_file);

    // Loop over all json elements
    for (rapidjson::Value::ConstMemberIterator itr = 
            materials_document.MemberBegin();
            itr != materials_document.MemberEnd(); ++itr)
    {
        // Get each key, this is the material code as an ascii character
        char material_code = itr->name.GetString()[0];
        Material material;

        // Store the material data inside a material struct, with fixed
        // size for the name, colour and state strings.
        for (int i = 0; i < 128; i++) {
            material.name[i]=itr->value["name"].GetString()[i];
        } 
        for (int i = 0; i < 8; i++) {
            material.colour[i]=itr->value["colour"].GetString()[i];
        }

        std::string state_string = itr->value["state"].GetString();

        material.state = state_from_string(state_string);

        material.density = itr->value["density"].GetInt();

        material_data[material_code] = material;
    }

    for (int material = 0; material < 256; material++) {

        char* colour = material_data[material].colour;

        // Convert the raw #RRGGBB- code into 3 integers from 0-256
        int r = hex2(colour,1);
        int g = hex2(colour,3);
        int b = hex2(colour,5);

        float stale_time = fmin(STALE_TIME,32);
        // 1st 32 materials = debugging colours, since " " is the 1st reasonable cell name.
        if (material < STALE_TIME) {
            r = 256 - material * (256.0f / STALE_TIME);
            g = material * (256.0f / STALE_TIME);
            b = 50;
        }
        if (r > 256 || r < 0) r = 0;
        if (g > 256 || g < 0) g = 0;
        if (b > 256 || b < 0) b = 0;
        
        material_colours[3 * material + 0] = r/256.0;
        material_colours[3 * material + 1] = g/256.0;
        material_colours[3 * material + 2] = b/256.0;
    }

    return 0;
}

Material* get_material_data() {
    return material_data;
}
Material get_material_data(char material_id) {
    return material_data[material_id];
}
float* get_material_colours() {
    return material_colours;
}
float* get_material_colour(char material_id) {
    return material_colours + (3 * material_id);
}
