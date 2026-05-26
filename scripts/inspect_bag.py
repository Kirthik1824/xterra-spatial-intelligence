import sys
from pathlib import Path
from rosbags.highlevel import AnyReader
from rosbags.typesys import get_typestore, Stores

def inspect_bag(bag_path):
    print(f"Opening bag at {bag_path}...")
    
    # Track which topics we have already inspected
    inspected_topics = set()
    typestore = get_typestore(Stores.LATEST)
    
    with AnyReader([Path(bag_path)], default_typestore=typestore) as reader:
        # reader.connections is a list of connections in the bag
        print("\nAvailable Topics:")
        for conn in reader.connections:
            print(f"  Topic: {conn.topic} | Type: {conn.msgtype} | Msgcount: {conn.msgcount}")
            
        print("\nReading messages to inspect structure of each topic...")
        for connection, timestamp, rawdata in reader.messages():
            topic = connection.topic
            msgtype = connection.msgtype
            
            if topic not in inspected_topics:
                inspected_topics.add(topic)
                print("\n" + "="*80)
                print(f"Topic: {topic}")
                print(f"Type: {msgtype}")
                print(f"Timestamp (nanoseconds): {timestamp}")
                
                try:
                    # Deserialize message
                    msg = reader.deserialize(rawdata, msgtype)
                    print(f"Successfully deserialized. Python object type: {type(msg)}")
                    
                    # Print message attributes
                    if hasattr(msg, '__slots__') or hasattr(msg, '__dict__'):
                        slots = msg.__slots__ if hasattr(msg, '__slots__') else msg.__dict__.keys()
                        print(f"Attributes ({len(slots)}):")
                        for slot in slots:
                            val = getattr(msg, slot)
                            val_type = type(val).__name__
                            
                            # Print a summary of the attribute
                            if slot in ['data', 'data_']:
                                print(f"  {slot} (bytes): length = {len(val)}")
                            elif slot == 'fields':
                                # PointCloud2 fields details
                                print(f"  {slot}:")
                                for f in val:
                                    print(f"    - name: {f.name}, offset: {f.offset}, datatype: {f.datatype}, count: {f.count}")
                            elif val_type in ['list', 'tuple'] and len(val) > 10:
                                print(f"  {slot} ({val_type}): length = {len(val)}")
                            else:
                                # For objects, try to summarize
                                if hasattr(val, '__slots__'):
                                    nested_slots = val.__slots__
                                    nested_vals = {s: getattr(val, s) for s in nested_slots if not s.startswith('_')}
                                    print(f"  {slot} (object): {nested_vals}")
                                else:
                                    print(f"  {slot} ({val_type}): {val}")
                    else:
                        print(f"Message attributes: {dir(msg)}")
                except Exception as e:
                    print(f"Failed to deserialize or print message: {e}")
                    import traceback
                    traceback.print_exc()
                    
            # Stop if we inspected all topics
            if len(inspected_topics) == len(reader.connections):
                break
                
    print("\nInspection complete!")

if __name__ == "__main__":
    bag_dir = "data/mrl_demo_slam_4"
    if len(sys.argv) > 1:
        bag_dir = sys.argv[1]
    inspect_bag(bag_dir)
